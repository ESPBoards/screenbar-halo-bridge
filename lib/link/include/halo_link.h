/* SPDX-License-Identifier: GPL-3.0-only */
/* Turns "the lamp should look like this" into radio frames, and keeps track of
 * what the lamp actually is, from our ACKs and from what the remote sends.
 *
 * Pure logic: the caller does the radio work and the waiting:
 *
 *   while (halo_link_next(&l, now_ms, &tx)) {
 *       wait tx.delay_ms, passing every decoded frame to halo_link_heard();
 *       if (!halo_link_pending(&l)) continue;   // the remote took over meanwhile
 *       send tx.frame at tx.gain;
 *       event = halo_link_acked(&l, the lamp's ACK, or NULL);
 *   }
 *
 * halo_link_set_target() may be called at any time: latest wins. While idle,
 * halo_link_query_due() says when next() has a question for the lamp.
 *
 * Asking the lamp. The remote asks after a press: FE 00, FF 00, FD 00, FF 00,
 * about 75 ms apart. The lamp answers in its ACKs, one frame late: FA with the
 * lights in the ACKs of FE 00 and FD 00, then FC with the temperature in the
 * ACK of the frame after FE 00, FB with the brightness in the one after FD 00.
 * It answers while off too. Its ACK data is prepared one frame ahead, so it
 * still shows the old state in the ACK of a state frame and of the frame right
 * after: it's only trusted from the second frame without state.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "halo_esb.h"
#include "halo_lamp.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t address;
    uint8_t gain;            /* first two tries */
    uint8_t retry_gain;      /* from the third: a weak link gets a bit more power */
    uint8_t max_attempts;
    uint16_t retry_min_ms;   /* random gap before the second try, so we don't stay in step */
    uint16_t retry_max_ms;   /* with whatever made the first fail; each later gap is 3x wider */
    /* Sending like the remote. The lamp acts on a lone frame's power bit only:
     * it seems to apply the rest of a state when another frame follows. So the
     * remote sends every state 3 times, each copy with a new PID 100 ms after
     * the last, and when it wakes up it first sends two FF 00 wake-ups, 100 ms
     * apart, the first copy 4 ms after the second (docs/protocol.md).
     * copies 0 means 1 and wake_frames 0 none: one frame per state.
     */
    uint8_t copies;          /* every state frame this many times, each ACKed, each with a new PID */
    uint8_t wake_frames;     /* wake-ups before a state when nothing went out for wake_idle_ms */
    uint16_t copy_gap_ms;    /* between copies, between wake-ups, and between two states */
    uint16_t wake_lead_ms;   /* from the last wake-up to the first copy */
    uint16_t wake_idle_ms;
    /* 0: never ask the lamp. Otherwise ask it after init, after a command it
     * didn't answer and on halo_link_query(), when idle and something is unknown.
     * If something is still unknown after asking, ask again this long after,
     * the wait doubling up to HALO_LINK_QUERY_CAP_MS.
     */
    uint16_t query_retry_ms;
} halo_link_config_t;

#define HALO_LINK_QUERY_CAP_MS 600000u

typedef struct {
    halo_esb_frame_t frame;
    uint8_t gain;
    uint16_t delay_ms;       /* wait this long before sending */
    uint8_t attempt;         /* 1 for a fresh frame */
} halo_link_tx_t;

typedef enum {
    HALO_LINK_NONE,
    HALO_LINK_DONE,          /* the lamp now matches the target */
    HALO_LINK_FAILED,        /* gave up; target dropped, and what the frame carried is now unknown */
    HALO_LINK_REMOTE,        /* the remote changed the lamp; known state updated */
    HALO_LINK_CANCELLED,     /* ...and that replaced a target we were still sending */
    HALO_LINK_LEARNED,       /* the lamp said what it shows, and that changed the known state */
} halo_link_event_t;

typedef struct {
    halo_link_config_t cfg;
    halo_known_t known;
    halo_lamp_t target;
    bool has_target;
    bool retrying;           /* current isn't confirmed yet: the same payload again is its retry, same PID */
    bool awaiting_result;    /* next() handed out a frame, result() not called yet */
    halo_link_tx_t current;
    uint32_t rng;
    uint8_t wakes_left;      /* wake-ups still to send before the copies */
    uint8_t copies_left;     /* copies still to get ACKed, the one on the air included; 0: no state being sent */
    uint8_t burst[2];        /* the payload those copies carry */
    bool retargeted;         /* set_target changed the target since those copies started */
    uint8_t copies_acked;
    bool sending_wake;       /* current is a wake-up */
    bool sent_any;
    uint32_t slot_ms;        /* when current's first try was due */
    uint32_t last_ms;        /* when the last frame was due */
    /* Asking the lamp. */
    bool query_wanted;       /* ask when idle while something is unknown */
    bool query_timed;        /* ...but not before query_at_ms */
    bool sending_query;      /* current is a question */
    uint8_t query_left;      /* questions still to get through, the one on the air included; 0: not asking */
    uint32_t query_at_ms;
    uint32_t query_wait_ms;  /* the next wait, if this round leaves something unknown */
    /* Frames without state the lamp got since a state frame it may have got:
     * its ACK data is current from the second one (ours and the remote's).
     */
    uint8_t calm;
    bool heard_any;          /* heard_pid and heard_payload: the remote's last frame, none of ours since */
    bool heard_open;         /* ...and its ACK may still come */
    bool heard_state;        /* ...and it carried state */
    uint8_t heard_pid;
    uint8_t heard_payload[2];
} halo_link_t;

/* seed: anything random (esp_random on the S3). It picks the first PID, so a
 * reboot doesn't reuse the lamp's last one.
 */
void halo_link_init(halo_link_t *l, const halo_link_config_t *cfg, uint32_t seed);

/* Latest wins: replaces any target still being sent. Returns DONE when the lamp
 * already matches, so the caller gets an answer even when nothing is sent.
 * Power on with neither light means off: the lamp can't show that.
 */
halo_link_event_t halo_link_set_target(halo_link_t *l, const halo_lamp_t *target);

/* The next frame to send. False when there's nothing to do. now_ms: any
 * millisecond clock (it may wrap), for the gaps between copies and to know
 * when the lamp needs waking.
 */
bool halo_link_next(halo_link_t *l, uint32_t now_ms, halo_link_tx_t *tx);

#define HALO_LINK_RETRY_CAP_MS 1000u
/* The random gap before try `attempt` (2 or later) is drawn from [lo, hi]. */
void halo_link_retry_window(const halo_link_config_t *cfg, unsigned attempt, unsigned *lo, unsigned *hi);

/* Whether the frame next() handed out should still be sent. A remote press
 * during the wait withdraws it: sending it would undo what the person just did.
 */
bool halo_link_pending(const halo_link_t *l);

/* Report the outcome of the frame next() returned: the lamp's ACK, or NULL if
 * none came. The ACK's data may tell what the lamp shows: then LEARNED, unless
 * the frame's own outcome has more to say.
 */
halo_link_event_t halo_link_acked(halo_link_t *l, const halo_esb_frame_t *ack);

/* The same, for an ACK whose data we don't have. */
halo_link_event_t halo_link_result(halo_link_t *l, bool acked);

/* Ask the lamp what it shows when idle, if something is unknown. Doesn't cut
 * short a wait after asking left something unknown.
 */
void halo_link_query(halo_link_t *l);

/* Whether next() would start asking the lamp now. */
bool halo_link_query_due(const halo_link_t *l, uint32_t now_ms);

/* Feed every frame the listener decodes, the lamp's ACKs included. Ignores
 * anything not from our lamp or its remote. The remote's frames also move our
 * PID on, so our next new frame can't be dropped as a repeat of the remote's
 * last one. The lamp's answers to the remote's questions return LEARNED.
 */
halo_link_event_t halo_link_heard(halo_link_t *l, const halo_esb_frame_t *frame);

#ifdef __cplusplus
}
#endif
