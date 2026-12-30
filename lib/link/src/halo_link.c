/* SPDX-License-Identifier: GPL-3.0-only */
#include "halo_link.h"

#include "halo_payload.h"

static uint32_t next_random(halo_link_t *l)
{
    uint32_t x = l->rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return l->rng = x;
}

void halo_link_init(halo_link_t *l, const halo_link_config_t *cfg, uint32_t seed)
{
    *l = (halo_link_t){.cfg = *cfg, .rng = seed ? seed : 0x9e3779b9u};
    l->current.frame.pid = (uint8_t)(next_random(l) & 3);
    l->query_wanted = cfg->query_retry_ms != 0;   /* nothing is known yet */
    l->query_wait_ms = cfg->query_retry_ms;
}

static const uint8_t WAKE_PAYLOAD[2] = {0xff, 0x00};
/* The remote's questions, in its order (halo_link.h). */
static const uint8_t QUERY[][2] = {{0xfe, 0x00}, {0xff, 0x00}, {0xfd, 0x00}, {0xff, 0x00}};
#define QUERY_COUNT ((uint8_t)(sizeof QUERY / sizeof QUERY[0]))

/* What the lamp puts in its ACKs: a kind, then a value. */
#define ACK_LIGHTS      0xfau
#define ACK_BRIGHTNESS  0xfbu
#define ACK_TEMPERATURE 0xfcu
/* ACK_LIGHTS' value. 0x60 was set in every one seen on the bench and the low
 * bits never: anything else means something we don't understand.
 */
#define LIGHTS_POWER      0x80u
#define LIGHTS_BACK       0x10u
#define LIGHTS_FRONT      0x08u
#define LIGHTS_FIXED_MASK 0x67u
#define LIGHTS_FIXED      0x60u

/* Anything but a wake-up or a question may change what the lamp shows. */
static bool is_state(const uint8_t payload[2])
{
    return halo_payload_decode(payload).kind != HALO_PAYLOAD_WAKE;
}

static bool all_known(const halo_known_t *k)
{
    return k->lights_known && k->brightness_known && k->temperature_known;
}

/* Drops the copies and wake-ups still to come too. */
static void drop_target(halo_link_t *l)
{
    l->has_target = false;
    l->retrying = false;
    l->copies_left = 0;
    l->wakes_left = 0;
}

static bool lights_match(const halo_known_t *k, const halo_lamp_t *t)
{
    return k->lights_known && k->lamp.power == t->power && k->lamp.front == t->front && k->lamp.back == t->back;
}

/* The next payload the target needs, or false if the lamp already matches.
 * Brightness first: on a change of both, that's the one people notice.
 */
static bool plan(const halo_link_t *l, halo_payload_t *p)
{
    const halo_lamp_t *t = &l->target;
    const halo_known_t *k = &l->known;
    bool lights = lights_match(k, t);
    *p = (halo_payload_t){.kind = HALO_PAYLOAD_BRIGHTNESS, .power = t->power, .front = t->front, .back = t->back,
                          .value = t->brightness};
    if (!t->power) {
        return !lights;   /* brightness and temperature don't matter while off */
    }
    /* The power bit acts at once, with the lights the lamp remembers. To light
     * others, set them while it's still off, or the old ones flash first.
     */
    if (k->lights_known && !k->lamp.power && (k->lamp.front != t->front || k->lamp.back != t->back)) {
        p->power = false;
        return true;
    }
    if (!lights || !k->brightness_known || k->lamp.brightness != t->brightness) {
        return true;
    }
    if (!k->temperature_known || k->lamp.temperature != t->temperature) {
        p->kind = HALO_PAYLOAD_TEMPERATURE;
        p->value = t->temperature;
        return true;
    }
    return false;
}

/* What a state frame tells us. Only a lit lamp shows its brightness and
 * temperature; we don't know what the lamp does with the value in an "off" frame.
 */
static void learn(halo_known_t *k, const halo_payload_t *p)
{
    k->lamp.power = p->power;
    k->lamp.front = p->front;
    k->lamp.back = p->back;
    k->lights_known = true;
    if (!p->power) {
        return;
    }
    if (p->kind == HALO_PAYLOAD_BRIGHTNESS) {
        k->lamp.brightness = p->value;
        k->brightness_known = true;
    } else if (p->kind == HALO_PAYLOAD_TEMPERATURE) {
        k->lamp.temperature = p->value;
        k->temperature_known = true;
    }
}

/* The lamp may or may not show what this frame carries. */
static void forget(halo_known_t *k, const halo_payload_t *p)
{
    k->lights_known = false;
    if (p->power && p->kind == HALO_PAYLOAD_BRIGHTNESS) {
        k->brightness_known = false;
    }
    if (p->power && p->kind == HALO_PAYLOAD_TEMPERATURE) {
        k->temperature_known = false;
    }
}

halo_link_event_t halo_link_set_target(halo_link_t *l, const halo_lamp_t *target)
{
    halo_lamp_t t = *target;
    if (t.brightness < HALO_BRIGHTNESS_MIN) {
        t.brightness = HALO_BRIGHTNESS_MIN;
    }
    if (t.brightness > HALO_BRIGHTNESS_MAX) {
        t.brightness = HALO_BRIGHTNESS_MAX;
    }
    if (t.temperature > HALO_TEMPERATURE_WARM) {
        t.temperature = HALO_TEMPERATURE_WARM;
    }
    if (!t.front && !t.back) {
        t.power = false;
        bool keep = l->known.lights_known && (l->known.lamp.front || l->known.lamp.back);
        t.front = keep ? l->known.lamp.front : true;
        t.back = keep ? l->known.lamp.back : true;
    }
    halo_lamp_t *o = &l->target;
    if (!l->has_target || o->power != t.power || o->front != t.front || o->back != t.back ||
        o->brightness != t.brightness || o->temperature != t.temperature) {
        l->retargeted = true;
    }
    l->target = t;
    l->has_target = true;
    /* A target says more than the answers would: stop asking. If something is
     * still unknown once it's through, asking starts over.
     */
    if (l->query_left) {
        l->query_left = 0;
        l->wakes_left = 0;
    }
    /* With a frame on the air the known state is about to change, so only
     * result() can say whether we're done.
     */
    halo_payload_t p;
    if (!l->awaiting_result && !l->copies_left && !plan(l, &p)) {
        drop_target(l);
        return HALO_LINK_DONE;
    }
    return HALO_LINK_NONE;   /* copies still to send: the last one's result() says DONE */
}

void halo_link_retry_window(const halo_link_config_t *cfg, unsigned attempt, unsigned *lo, unsigned *hi)
{
    /* Growing gaps: with fixed 5-15 ms ones all five tries fell inside ~0.1 s,
     * and one burst of interference took every one of them.
     */
    unsigned a = cfg->retry_min_ms, b = cfg->retry_max_ms > a ? cfg->retry_max_ms : a;
    for (unsigned k = 2; k < attempt && b < HALO_LINK_RETRY_CAP_MS; k++) {
        a *= 3;
        b *= 3;
    }
    *lo = a < HALO_LINK_RETRY_CAP_MS ? a : HALO_LINK_RETRY_CAP_MS;
    *hi = b < HALO_LINK_RETRY_CAP_MS ? b : HALO_LINK_RETRY_CAP_MS;
}

/* Milliseconds until `gap` after the current frame's first try, 0 if past. */
static uint16_t gap_left(const halo_link_t *l, uint32_t now_ms, unsigned gap)
{
    int32_t d = (int32_t)(l->slot_ms + gap - now_ms);
    return l->sent_any && d > 0 ? (uint16_t)d : 0;
}

/* Hands out pl: the same frame again with its PID while current isn't through,
 * else a new frame with the next PID, `gap` ms after the last one's first try.
 */
static void emit(halo_link_t *l, uint32_t now_ms, const uint8_t pl[2], unsigned gap, bool wake, bool query,
                 halo_link_tx_t *tx)
{
    halo_link_tx_t *c = &l->current;
    if (l->retrying && c->frame.payload[0] == pl[0] && c->frame.payload[1] == pl[1]) {
        /* Same frame again: same PID, so if the lamp did get the last one and
         * only its ACK was lost, the lamp drops this as a duplicate.
         */
        c->attempt++;
        unsigned lo, hi;
        halo_link_retry_window(&l->cfg, c->attempt, &lo, &hi);
        c->delay_ms = (uint16_t)(lo + next_random(l) % (hi - lo + 1u));
        c->gain = c->attempt >= 3 ? l->cfg.retry_gain : l->cfg.gain;
    } else {
        /* New content, or a copy: a new PID, or the lamp would drop it as a repeat. */
        c->frame = (halo_esb_frame_t){.address = l->cfg.address, .pid = (uint8_t)((c->frame.pid + 1) & 3),
                                      .length = 2, .payload = {pl[0], pl[1]}};
        c->attempt = 1;
        c->delay_ms = gap_left(l, now_ms, gap);
        c->gain = l->cfg.gain;
        l->retrying = true;
        l->sending_wake = wake;
        l->sending_query = query;
        l->slot_ms = now_ms + c->delay_ms;
    }
    l->last_ms = now_ms + c->delay_ms;
    l->sent_any = true;
    l->awaiting_result = true;
    *tx = *c;
}

static bool idle_for_wake(const halo_link_t *l, uint32_t now_ms)
{
    return !l->sent_any || (int32_t)(now_ms - l->last_ms) >= (int32_t)l->cfg.wake_idle_ms;
}

void halo_link_query(halo_link_t *l)
{
    if (l->cfg.query_retry_ms && !all_known(&l->known)) {
        l->query_wanted = true;
    }
}

bool halo_link_query_due(const halo_link_t *l, uint32_t now_ms)
{
    return l->query_wanted && !l->query_left && !l->has_target && !l->awaiting_result && !all_known(&l->known) &&
           (!l->query_timed || (int32_t)(now_ms - l->query_at_ms) >= 0);
}

/* Known by now, however: nothing to ask, and the next time something goes unknown, ask at once. */
static void query_settled(halo_link_t *l)
{
    l->query_wanted = false;
    l->query_timed = false;
    l->query_wait_ms = l->cfg.query_retry_ms;
}

/* The last question is through. */
static void query_done(halo_link_t *l)
{
    if (all_known(&l->known)) {
        query_settled(l);
        return;
    }
    /* No answer, or one we don't understand: maybe the lamp is off at the wall. */
    l->query_timed = true;
    l->query_at_ms = l->last_ms + l->query_wait_ms;
    l->query_wait_ms = l->query_wait_ms * 2u < HALO_LINK_QUERY_CAP_MS ? l->query_wait_ms * 2u : HALO_LINK_QUERY_CAP_MS;
}

static bool next_query(halo_link_t *l, uint32_t now_ms, halo_link_tx_t *tx)
{
    if (!l->query_left) {
        if (l->query_wanted && all_known(&l->known)) {
            query_settled(l);
        }
        if (!halo_link_query_due(l, now_ms)) {
            return false;
        }
        l->query_left = QUERY_COUNT;
        l->query_timed = false;
        /* At least one wake-up: the answers are only current from the second frame without state. */
        uint8_t w = idle_for_wake(l, now_ms) ? l->cfg.wake_frames : 0;
        l->wakes_left = w ? w : 1;
    }
    bool wake = l->wakes_left > 0;
    emit(l, now_ms, wake ? WAKE_PAYLOAD : QUERY[QUERY_COUNT - l->query_left], l->cfg.copy_gap_ms, wake, !wake, tx);
    return true;
}

bool halo_link_next(halo_link_t *l, uint32_t now_ms, halo_link_tx_t *tx)
{
    if (!l->has_target) {
        return next_query(l, now_ms, tx);
    }
    halo_payload_t p;
    bool need = plan(l, &p);
    uint8_t payload[2];
    if (need && !halo_payload_encode(&p, payload)) {
        /* set_target's clamps rule this out; if one ever misses, drop the target rather than send junk. */
        drop_target(l);
        return false;
    }
    /* A state already going out keeps going until all its copies are through,
     * even once the first ACK says the lamp has it (the lamp shows it only when
     * the next frame arrives) and the plan has moved on to the next setting.
     * Only a new target that needs something else starts afresh.
     */
    bool keep = l->copies_left &&
                (!l->retargeted || !need || (payload[0] == l->burst[0] && payload[1] == l->burst[1]));
    if (!keep) {
        if (!need) {
            return false;
        }
        bool idle = idle_for_wake(l, now_ms);
        l->burst[0] = payload[0];
        l->burst[1] = payload[1];
        l->retargeted = false;
        l->copies_acked = 0;
        l->copies_left = l->cfg.copies ? l->cfg.copies : 1;
        l->wakes_left = idle ? l->cfg.wake_frames : 0;
    }
    bool wake = l->wakes_left > 0;
    unsigned gap = l->sending_wake && !wake ? l->cfg.wake_lead_ms : l->cfg.copy_gap_ms;
    emit(l, now_ms, wake ? WAKE_PAYLOAD : l->burst, gap, wake, false, tx);
    return true;
}

bool halo_link_pending(const halo_link_t *l)
{
    return l->awaiting_result;
}

static halo_link_event_t outcome(halo_link_t *l, bool acked)
{
    l->awaiting_result = false;
    if (l->sending_query) {
        /* A question carries no state either. */
        if (acked || l->current.attempt >= l->cfg.max_attempts) {
            l->retrying = false;
            if (l->query_left && !--l->query_left) {
                query_done(l);
            }
        }
        return HALO_LINK_NONE;
    }
    if (l->sending_wake) {
        /* A wake-up carries no state: once through, or out of tries, on to the copies. */
        if (acked || l->current.attempt >= l->cfg.max_attempts) {
            l->retrying = false;
            l->wakes_left = l->wakes_left ? (uint8_t)(l->wakes_left - 1) : 0;
        }
        return HALO_LINK_NONE;
    }
    halo_payload_t sent = halo_payload_decode(l->current.frame.payload);
    if (acked) {
        l->retrying = false;
        l->copies_left = l->copies_left ? (uint8_t)(l->copies_left - 1) : 0;
        l->copies_acked++;
        /* With copies, one through isn't enough: the lamp shows a state once
         * another frame follows it, and the copies may get cut short (a new
         * target, the remote). Two through and the lamp shows it.
         */
        if (l->copies_acked >= (l->cfg.copies >= 2 ? 2u : 1u)) {
            learn(&l->known, &sent);
        } else {
            forget(&l->known, &sent);
        }
    } else {
        /* The lamp may have applied it and only the ACK got lost, so whatever
         * this frame carries is now unknown and gets sent again.
         */
        forget(&l->known, &sent);
        if (l->current.attempt >= l->cfg.max_attempts) {
            drop_target(l);
            halo_link_query(l);   /* then ask the lamp what it shows */
            return HALO_LINK_FAILED;
        }
    }
    if (l->copies_left) {
        return HALO_LINK_NONE;
    }
    halo_payload_t p;
    if (!plan(l, &p)) {
        drop_target(l);
        return HALO_LINK_DONE;
    }
    return HALO_LINK_NONE;
}

static bool same_known(const halo_known_t *a, const halo_known_t *b)
{
    return a->lights_known == b->lights_known && a->brightness_known == b->brightness_known &&
           a->temperature_known == b->temperature_known && a->lamp.power == b->lamp.power &&
           a->lamp.front == b->lamp.front && a->lamp.back == b->lamp.back &&
           (!a->brightness_known || a->lamp.brightness == b->lamp.brightness) &&
           (!a->temperature_known || a->lamp.temperature == b->lamp.temperature);
}

/* What an ACK's data says the lamp shows. True if that changed the known state. */
static bool learn_ack(halo_known_t *k, const uint8_t data[2])
{
    halo_known_t before = *k;
    uint8_t v = data[1];
    switch (data[0]) {
    case ACK_LIGHTS:
        if ((v & LIGHTS_FIXED_MASK) != LIGHTS_FIXED || !(v & (LIGHTS_FRONT | LIGHTS_BACK))) {
            return false;
        }
        k->lamp.power = v & LIGHTS_POWER;
        k->lamp.front = v & LIGHTS_FRONT;
        k->lamp.back = v & LIGHTS_BACK;
        k->lights_known = true;
        break;
    case ACK_BRIGHTNESS:
        if (v < HALO_BRIGHTNESS_MIN || v > HALO_BRIGHTNESS_MAX) {
            return false;
        }
        k->lamp.brightness = v;
        k->brightness_known = true;
        break;
    case ACK_TEMPERATURE:
        if (v > HALO_TEMPERATURE_WARM) {
            return false;
        }
        k->lamp.temperature = v;
        k->temperature_known = true;
        break;
    default:
        return false;
    }
    return !same_known(&before, k);
}

/* A frame the lamp got without state: whether its ACK's data is current. */
static bool calm_step(halo_link_t *l)
{
    bool current = l->calm > 0;
    if (l->calm < UINT8_MAX) {
        l->calm++;
    }
    return current;
}

halo_link_event_t halo_link_acked(halo_link_t *l, const halo_esb_frame_t *ack)
{
    if (!l->awaiting_result) {
        return HALO_LINK_NONE;
    }
    l->heard_any = l->heard_open = false;   /* the lamp's last frame is ours now */
    bool learned = false;
    if (is_state(l->current.frame.payload)) {
        l->calm = 0;   /* the lamp may have got it, ACK or not */
    } else if (ack) {
        /* While a target goes out, its frames say what the lamp will show. */
        learned = calm_step(l) && !l->has_target && ack->length == 2 && learn_ack(&l->known, ack->payload);
    }
    halo_link_event_t e = outcome(l, ack != NULL);
    return e == HALO_LINK_NONE && learned ? HALO_LINK_LEARNED : e;
}

halo_link_event_t halo_link_result(halo_link_t *l, bool acked)
{
    return halo_link_acked(l, acked ? &(halo_esb_frame_t){.length = 0} : NULL);
}

/* The lamp's ACK to the remote's last frame: its answer, if the remote asked. */
static halo_link_event_t heard_ack(halo_link_t *l, const halo_esb_frame_t *ack)
{
    if (!l->heard_open || (ack->pid & 3) != l->heard_pid) {
        return HALO_LINK_NONE;
    }
    l->heard_open = false;
    if (l->heard_state || !calm_step(l) || l->has_target || ack->length != 2 || !learn_ack(&l->known, ack->payload)) {
        return HALO_LINK_NONE;
    }
    return HALO_LINK_LEARNED;
}

static halo_link_event_t heard_state(halo_link_t *l, const halo_esb_frame_t *frame)
{
    halo_payload_t p = halo_payload_decode(frame->payload);
    halo_known_t before = l->known;
    switch (p.kind) {
    case HALO_PAYLOAD_BRIGHTNESS:
    case HALO_PAYLOAD_TEMPERATURE:
        learn(&l->known, &p);
        break;
    case HALO_PAYLOAD_FAVOURITE:
        learn(&l->known, &p);
        l->known.brightness_known = l->known.temperature_known = false;   /* preset values aren't in the frame */
        break;
    case HALO_PAYLOAD_AUTO:
    case HALO_PAYLOAD_AUTO_STREAM:
        /* Auto frames don't carry the lights reliably (60 01 has power clear), and the lamp now picks
         * brightness and temperature itself.
         */
        l->known.brightness_known = l->known.temperature_known = false;
        break;
    default:
        return HALO_LINK_NONE;   /* wake-up and unknown frames carry no state */
    }
    if (same_known(&before, &l->known)) {
        return HALO_LINK_NONE;   /* the remote repeats every state 3 times */
    }
    if (l->has_target) {
        /* A person just used the remote: newer than whatever HA asked for.
         * A frame still waiting for its retry gap is withdrawn too, and so are
         * the copies still to come.
         */
        drop_target(l);
        l->awaiting_result = false;
        return HALO_LINK_CANCELLED;
    }
    return HALO_LINK_REMOTE;
}

halo_link_event_t halo_link_heard(halo_link_t *l, const halo_esb_frame_t *frame)
{
    if (frame->address != l->cfg.address) {
        return HALO_LINK_NONE;
    }
    if (frame->no_ack) {
        return heard_ack(l, frame);
    }
    if (!halo_esb_is_command(frame)) {
        return HALO_LINK_NONE;
    }
    /* A repeat (same PID and payload) is dropped by the lamp: it changes nothing,
     * and its ACK, if the first one's wasn't heard, stands for the first's.
     */
    uint8_t pid = frame->pid & 3;
    if (!l->heard_any || pid != l->heard_pid || frame->payload[0] != l->heard_payload[0] ||
        frame->payload[1] != l->heard_payload[1]) {
        l->heard_any = l->heard_open = true;
        l->heard_pid = pid;
        l->heard_payload[0] = frame->payload[0];
        l->heard_payload[1] = frame->payload[1];
        l->heard_state = is_state(frame->payload);
        if (l->heard_state) {
            l->calm = 0;
        }
    }
    halo_link_event_t e = heard_state(l, frame);
    /* The lamp drops a frame with the same PID and payload as the last one it
     * got, whoever sent it. A retry or a frame already handed out keeps its PID.
     */
    if (!l->awaiting_result && !l->retrying) {
        l->current.frame.pid = frame->pid & 3;
    }
    return e;
}
