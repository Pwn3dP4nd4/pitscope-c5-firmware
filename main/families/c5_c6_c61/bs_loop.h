/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 ESPsoup contributors
 *
 * ESP32-C5 BitScrambler in loopback mode (memory -> GDMA TX -> BitScrambler -> GDMA RX -> memory), asynchronous.
 *
 * ESP-IDF's bitscrambler_loopback_run() blocks until the transfer is done and leaves the GDMA data burst off; both
 * are too slow for the 40 MB/s PARLIO ring (measured with BSLIVE: 17 MB/s without burst, 39.3 MB/s = all data with
 * a 32-byte burst).  The driver keeps its GDMA channels, link lists and semaphore private, so bsl_mirror_t mirrors
 * the start of bitscrambler_loopback_t (esp_driver_bitscrambler/src/bitscrambler_loopback.c) of the ESP-IDF
 * revision pinned in firmware-targets.json; bsl_open() checks the mirror before using it.
 *
 * BitScrambler facts measured on the C5 (rev 1.2, BSBENCH/BSLUT/BSLUT8):
 *  - about 39.8 million instructions per second (two LUT lookups per byte: 19.3 MB/s, burst or not);
 *  - the LUT address is taken from O16.. of the previous cycle's output (16-bit LUT: O16..O25; the ESP-IDF
 *    documentation says "the most significant N bits"), the LUT answers one cycle later.
 */
#pragma once
#include "driver/bitscrambler.h"
#include "driver/bitscrambler_loopback.h"
#include "hal/bitscrambler_peri_select.h"
#include "esp_private/gdma.h"
#include "esp_private/gdma_link.h"
#include "hal/ahb_dma_ll.h"
#include "hal/gdma_channel.h"
#include "freertos/semphr.h"

typedef struct {
    struct { bitscrambler_config_t cfg; void *hw; void *clean_up; void *ctx; bool loopback; } bs;
    gdma_channel_handle_t tx, rx;
    gdma_link_list_handle_t txl, rxl;
    SemaphoreHandle_t done;
    size_t max;
} bsl_mirror_t;

/* Loopback BitScrambler on the GPSPI2 DMA trigger (unused here), program + optional LUT, data burst (0 = off). */
static esp_err_t bsl_open(bitscrambler_handle_t *h, const void *prog, const void *lut, size_t lut_bytes, size_t max, unsigned burst) {
    esp_err_t e = bitscrambler_loopback_create(h, SOC_BITSCRAMBLER_ATTACH_GPSPI2, max);
    if (e) return e;
    bsl_mirror_t *m = (bsl_mirror_t *)*h;
    if (!m->bs.loopback || !m->tx || !m->rx || !m->txl || !m->rxl || !m->done || m->max != max) e = ESP_ERR_INVALID_VERSION;
    if (!e && burst) {
        gdma_transfer_config_t tc = { .max_data_burst_size = burst };
        e = gdma_config_transfer(m->tx, &tc);
        if (!e) e = gdma_config_transfer(m->rx, &tc);
    }
    if (!e) e = bitscrambler_load_program(*h, prog);
    if (!e && lut) e = bitscrambler_load_lut(*h, (void *)lut, lut_bytes);
    if (e) { bitscrambler_free(*h); *h = NULL; }
    return e;
}
/* Start one transfer (internal SRAM only: no cache maintenance).  out: nout bytes, the program decides how many it
 * writes; bsl_wait() reports them.  Same sequence as bitscrambler_loopback_run() without the wait. */
static esp_err_t bsl_start(bitscrambler_handle_t h, const void *in, size_t nin, void *out, size_t nout) {
    bsl_mirror_t *m = (bsl_mirror_t *)h;
    if (nin > m->max || nout > m->max) return ESP_ERR_INVALID_SIZE;
    (void)xSemaphoreTake(m->done, 0);                 /* stale completion of an abandoned transfer */
    gdma_reset(m->rx); gdma_reset(m->tx);
    bitscrambler_reset(h);
    gdma_buffer_mount_config_t bi = { .buffer = (void *)in, .buffer_alignment = 4, .length = nin,
                                      .flags = { .mark_eof = true, .mark_final = GDMA_FINAL_LINK_TO_NULL } };
    gdma_link_mount_buffers(m->txl, 0, &bi, 1, NULL);
    gdma_buffer_mount_config_t bo = { .buffer = out, .buffer_alignment = 4, .length = nout,
                                      .flags = { .mark_eof = false, .mark_final = GDMA_FINAL_LINK_TO_NULL } };
    gdma_link_mount_buffers(m->rxl, 0, &bo, 1, NULL);
    gdma_start(m->rx, gdma_link_get_head_addr(m->rxl));
    gdma_start(m->tx, gdma_link_get_head_addr(m->txl));
    return bitscrambler_start(h);
}
/* Wait for the transfer started last; false on timeout (then the channels are reset). */
static bool bsl_wait(bitscrambler_handle_t h, size_t *written, TickType_t timeout) {
    bsl_mirror_t *m = (bsl_mirror_t *)h;
    if (!xSemaphoreTake(m->done, timeout)) {
        gdma_reset(m->rx); gdma_reset(m->tx); bitscrambler_reset(h);
        if (written) *written = 0;
        return false;
    }
    if (written) *written = gdma_link_count_buffer_size_till_eof(m->rxl, 0);
    return true;
}
