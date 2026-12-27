/* SPDX-License-Identifier: GPL-3.0-only */
#include "sniff.h"

#include <inttypes.h>
#include <stdatomic.h>
#include <stdio.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "listener.h"

#define QUEUE_LEN 128   /* a dial turn is a few dozen frames */
#define STACK     4096
#define PRIORITY  2     /* under the listener's worker: printing must never slow decoding */
#define CORE      0

#define CAP_MAX 3u

enum { REC_RX, REC_TX, REC_CAP };

typedef struct {
    int64_t t_us;
    uint32_t block;
    halo_esb_frame_t frame;
    int32_t offset_hz;
    uint8_t weak_bits, attempt, gain;
    uint8_t kind;
    bool acked;
    /* REC_CAP */
    uint8_t found;   /* 0xff: no capture */
    halo_esb_frame_t cap[CAP_MAX];
    uint32_t cap_us[CAP_MAX];
} rec_t;

static QueueHandle_t queue;
static _Atomic uint32_t lost;

static void put(const rec_t *r)
{
    if (!queue || xQueueSend(queue, r, 0) != pdTRUE) {
        atomic_fetch_add_explicit(&lost, 1, memory_order_relaxed);
    }
}

void sniff_rx(const halo_heard_t *h)
{
    put(&(rec_t){.t_us = listener_block_us(h->block),
                 .block = h->block,
                 .frame = h->d.frame,
                 .offset_hz = (int32_t)h->d.offset_hz,
                 .weak_bits = h->d.weak_bits});
}

void sniff_tx(const halo_link_tx_t *tx, bool acked)
{
    put(&(rec_t){.t_us = esp_timer_get_time(),
                 .frame = tx->frame,
                 .attempt = tx->attempt,
                 .gain = tx->gain,
                 .kind = REC_TX,
                 .acked = acked});
}

void sniff_capture(const halo_detection_t *found, size_t count, bool captured)
{
    rec_t r = {.t_us = esp_timer_get_time(), .kind = REC_CAP, .found = captured ? (uint8_t)count : 0xff};
    for (size_t i = 0; captured && i < count && i < CAP_MAX; i++) {
        r.cap[i] = found[i].frame;
        r.cap_us[i] = found[i].start_us;
    }
    put(&r);
}

static void hex(char out[2 * HALO_ESB_MAX_PAYLOAD + 1], const halo_esb_frame_t *f)
{
    out[0] = '-';
    out[1] = 0;
    for (unsigned i = 0; i < f->length && i < HALO_ESB_MAX_PAYLOAD; i++) {
        snprintf(out + 2 * i, 3, "%02X", f->payload[i]);
    }
}

static void print_task(void *arg)
{
    (void)arg;
    uint32_t lost_seen = 0;
    printf("SNIFF start\n");
    for (;;) {
        rec_t r;
        if (xQueueReceive(queue, &r, pdMS_TO_TICKS(1000)) == pdTRUE) {
            const halo_esb_frame_t *f = &r.frame;
            char pl[2 * HALO_ESB_MAX_PAYLOAD + 1];
            hex(pl, f);
            long long ms = r.t_us / 1000, us = r.t_us % 1000;
            if (r.kind == REC_CAP) {
                if (r.found == 0xff) {
                    printf("SNIFF CAP none\n");
                } else {
                    printf("SNIFF CAP n=%u", (unsigned)r.found);
                    for (unsigned i = 0; i < r.found && i < CAP_MAX; i++) {
                        hex(pl, &r.cap[i]);
                        printf(" [addr=%08" PRIX32 " pid=%u no_ack=%u len=%u pl=%s at=%" PRIu32 "]", r.cap[i].address,
                               (unsigned)r.cap[i].pid, (unsigned)r.cap[i].no_ack, (unsigned)r.cap[i].length, pl,
                               r.cap_us[i]);
                    }
                    printf("\n");
                }
            } else if (r.kind == REC_TX) {
                printf("SNIFF TX t=%lld.%03lld addr=%08" PRIX32 " pid=%u no_ack=%u len=%u pl=%s att=%u gain=%u ack=%u\n",
                       ms, us, f->address, (unsigned)f->pid, (unsigned)f->no_ack, (unsigned)f->length, pl,
                       (unsigned)r.attempt, (unsigned)r.gain, (unsigned)r.acked);
            } else {
                printf("SNIFF RX t=%lld.%03lld blk=%" PRIu32 " addr=%08" PRIX32
                       " pid=%u no_ack=%u len=%u pl=%s off=%" PRId32 " weak=%u\n",
                       ms, us, r.block, f->address, (unsigned)f->pid, (unsigned)f->no_ack, (unsigned)f->length, pl,
                       r.offset_hz, (unsigned)r.weak_bits);
            }
        }
        uint32_t l = atomic_load_explicit(&lost, memory_order_relaxed);
        if (l != lost_seen) {
            printf("SNIFF LOST %" PRIu32 "\n", l - lost_seen);
            lost_seen = l;
        }
    }
}

void sniff_start(void)
{
    queue = xQueueCreate(QUEUE_LEN, sizeof(rec_t));
    configASSERT(queue);
    BaseType_t ok = xTaskCreatePinnedToCore(print_task, "sniff", STACK, NULL, PRIORITY, NULL, CORE);
    configASSERT(ok == pdPASS);
}
