/* SPDX-License-Identifier: GPL-3.0-only */
/* Diagnostics for CONFIG_HALO_SNIFF: one console line per frame heard or sent.
 *
 *   SNIFF RX t=<ms> blk=<stream position> addr=<hex> pid=<0-3> no_ack=<0|1> len=<n> pl=<hex|-> off=<Hz> weak=<bits>
 *   SNIFF TX t=<ms> addr=<hex> pid=<0-3> no_ack=0 len=<n> pl=<hex> att=<try> gain=<0-10> ack=<0|1>
 *   SNIFF CAP n=<frames found> [pid=.. no_ack=.. len=.. pl=.. at=<us into the capture>]...
 *                     what the capture after each send held (the ACK search), before the TX line
 *   SNIFF LOST <n>    lines dropped because the console fell behind
 *
 * t is esp_timer time to about 1 ms; the gap between two RX frames of one ring
 * run is exact from blk, at 0.5 us per block.
 */
#pragma once
#include <stdbool.h>

#include <stddef.h>

#include "halo_detect.h"
#include "halo_link.h"
#include "halo_listen.h"

void sniff_start(void);
/* Listener's worker, core 0: never blocks. */
void sniff_rx(const halo_heard_t *h);
/* Radio task, after each send and its ACK window. */
void sniff_tx(const halo_link_tx_t *tx, bool acked);
/* Radio task: the frames found in the capture after a send. captured false: no capture. */
void sniff_capture(const halo_detection_t *found, size_t count, bool captured);
