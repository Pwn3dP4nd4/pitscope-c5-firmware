/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 ESPsoup contributors / Peter Holzhauser
 *
 * ESP32-C5 gap-free I/Q path (ESPsoup extension, receive only):
 * modem diagnostic bus -> GPIO matrix -> PARLIO RX -> GDMA ring in SRAM bank 1.
 *
 * Attribution: the idea of routing the modem diagnostic (MODEM_DIAG) signals to
 * pads through the GPIO matrix and reading them back with PARLIO RX, and of
 * muting the Wi-Fi promiscuous filter during a run, comes from the C5VRX project
 * by konradit (GPL-3.0-only).  This file is an independent implementation; no
 * C5VRX code was copied.  Signal indices come from soc/gpio_sig_map.h
 * (MODEM_DIAG0_IDX), the dump registers from c5_engine.h; bit assignment, clock
 * and levels were determined by our own measurements.  See NOTICE.
 *
 * Measured on ESP32-C5 rev 1.0 boards:
 *  - MODEM_DIAG[0:19] carries the dump word: I = DIAG[0:9], Q = DIAG[10:19] (10-bit two's complement, device
 *    orientation like the dump; the host negates Q).  DIAG[20:31] are nearly static status bits.
 *  - With the pad output AND input enabled, PARLIO RX samples the pad level internally: no wires.
 *  - PARLIO RX delivers at most 40 MB/s (80/60 MHz requested -> 40.000 MB/s measured): 40 MS/s of 8 bits.
 *    PARLIO RX is at most 8 bits wide -> a 4-bit window of I and Q: byte = I[lsb+3:lsb] | Q[lsb+3:lsb] << 4
 *    (wraps when the signal exceeds the window, hence the level check / PLSB AUTO).
 *  - Infinite transaction with a soft delimiter (EOF every ring length) into a ring in SRAM bank 1 (the dump
 *    window, free while the CPU owns it): 62 s, 2.48e9 bytes, ~50000 ring wraps, bytes vs. esp_timer +0.006 ppm,
 *    i.e. no stall at the wraps; 0 overruns.
 *
 * CAUTION - side effect: during a PARLIO run the 8 data pads (default GPIO 0 1 3 4 5 7 10 23, see pc_pins,
 * change with PPINS) are driven as outputs and toggle at up to 40 MHz (lowest drive strength).  Do not use the
 * PARLIO path (VFMSRC 0, STRSRC 0, no PCAP/PRUN/PDIAG) on a board that has anything connected to those pins.
 */
#pragma once
#include "driver/parlio_rx.h"
#include "driver/gpio.h"
#include "esp_private/gpio.h"
#include "soc/io_mux_reg.h"
#include "esp_rom_gpio.h"
#include "soc/gpio_sig_map.h"
#include "soc/gpio_reg.h"
#include "crc_fast.h"

/* ------------------------------------------------------------ routing */
/* Default pads: header pads on the ESP32-C5-DevKitC-1 and the XIAO ESP32-C5 (not USB 13/14, flash/PSRAM 15-22,
 * UART0 11/12, RGB LED 27, BOOT 28).  Measured loopback consistency (same DIAG signal on all lines):
 * GPIO 0-10, 23, 24 agree 100 %, GPIO 25 only 98.2 %, GPIO 26 94.8 % -> not used.  PPINS changes them. */
static int8_t pc_pins[8] = {0, 1, 3, 4, 5, 7, 10, 23};
static uint8_t pc_map[8] = {6, 7, 8, 9, 16, 17, 18, 19}; /* PMAP: data line k <- MODEM_DIAG[pc_map[k]] (default I[9:6], Q[9:6]) */
static unsigned pc_drive = 0;                             /* PDRIVE: GPIO_DRIVE_CAP_0..3 */
static int pc_lsb = -1;                                   /* PLSB: window I[lsb+3:lsb]; -1 = AUTO (level check before a run) */
static unsigned pc_edge;                                  /* PEDGE: 0 sample on the rising PARLIO clock edge, 1 falling */
static unsigned pc_last_lsb = 6, pc_last_peak;            /* last AUTO result (PSTAT?) */

static void pc_map_window(uint8_t *m, unsigned lsb) {
    for (unsigned k = 0; k < 4; k++) { m[k] = (uint8_t)(lsb + k); m[4 + k] = (uint8_t)(10 + lsb + k); }
}
static void pc_route(const uint8_t *map) {
    for (unsigned k = 0; k < 8; k++) {
        int p = pc_pins[k];
        if (p < 0) continue;
        gpio_func_sel(p, PIN_FUNC_GPIO);
        gpio_set_pull_mode(p, GPIO_FLOATING);
        gpio_set_drive_capability(p, (gpio_drive_cap_t)pc_drive);
        gpio_input_enable(p);
        esp_rom_gpio_connect_out_signal(p, MODEM_DIAG0_IDX + map[k], false, false);   /* also sets the output enable */
    }
}
static void pc_unroute(void) {
    for (unsigned k = 0; k < 8; k++) if (pc_pins[k] >= 0) gpio_reset_pin(pc_pins[k]);
}

/* ------------------------------------------------- modem bus kept running */
/* PMODEM flags: 1 = dump engine free-running (count > 65535 never completes, as in fast_capture's long counts),
 * 2 = with SRAM ownership given to the modem (else the CPU keeps bank 1 and the ring may live there),
 * 4 = selector 3 + dump-first bit instead of the software trigger.  0 = only divider/clock registers.
 * The bus toggles in every mode (PDIAG); 1 is the default (measured with it). */
static unsigned pc_modem_flags = 1;
static bool pc_modem_on; static uint32_t pc_owner_saved; static unsigned pc_analog[2];
static void pc_modem_start(unsigned div) {
    if (pc_modem_on) return;
    prepare_rx(); rx_analog_apply(pc_analog);
    pc_owner_saved = REG_READ(SRAM_OWNER_REG);
    if (pc_modem_flags & 1) {
        uint32_t owner;
        dump_arm(div, 0x1ffffu, false, &owner);                 /* div, clocks, packing, owner = modem */
        if (!(pc_modem_flags & 2)) {                            /* give bank 1 back to the CPU */
            REG_WRITE(SRAM_OWNER_REG, pc_owner_saved);
            __asm__ volatile("fence rw,rw" ::: "memory"); (void)REG_READ(SRAM_OWNER_REG);
        }
        if (pc_modem_flags & 4) {
            REG_WRITE(DUMP_MODE, (REG_READ(DUMP_MODE) & ~0x001e0000u) | (3u << 17));
            REG_WRITE(DUMP_CTRL, (REG_READ(DUMP_CTRL) & 0x1ffffu) | (1u << 17));
            REG_SET_BIT(DUMP_CTRL, 1u << 31);
        } else dump_go();
    } else {
        REG_WRITE(DUMP_MODE, (REG_READ(DUMP_MODE) & ~0x00e00000u) | ((div & 7u) << 21));
        REG_WRITE(0x600a9c04, 0xffffffffu); REG_SET_BIT(0x600a0800, 4);
    }
    pc_modem_on = true;
}
static void pc_modem_stop(void) {
    if (!pc_modem_on) return;
    if (pc_modem_flags & 1) dump_halt(pc_owner_saved);
    rx_analog_restore(pc_analog);
    pc_modem_on = false;
}

/* --------------------------------------------- PDIAG: bus activity scan */
/* Route the 32 diagnostic signals 8 at a time and count level changes of each pad in n CPU reads of GPIO_IN
 * (CPU polling: activity / bit statistics only, not the sample rate).  Then the share of ones per signal. */
static void pc_diag_scan(unsigned n, unsigned div) {
    char h[400]; int o = snprintf(h, sizeof(h), "PDIAG");
    pc_modem_start(div);
    uint32_t ones[32];
    for (unsigned g = 0; g < 4; g++) {
        uint8_t m[8]; for (unsigned k = 0; k < 8; k++) m[k] = (uint8_t)(g * 8 + k);
        pc_route(m);
        esp_rom_delay_us(20);
        uint32_t cnt[8] = {0}, on[8] = {0}, prev = REG_READ(GPIO_IN_REG);
        for (unsigned j = 0; j < n; j++) {
            uint32_t x = REG_READ(GPIO_IN_REG), d = x ^ prev; prev = x;
            for (unsigned k = 0; k < 8; k++) { cnt[k] += (d >> pc_pins[k]) & 1u; on[k] += (x >> pc_pins[k]) & 1u; }
        }
        for (unsigned k = 0; k < 8; k++) { o += snprintf(h + o, sizeof(h) - o, " %" PRIu32, cnt[k]); ones[g * 8 + k] = on[k]; }
    }
    o += snprintf(h + o, sizeof(h) - o, " |");
    for (unsigned k = 0; k < 32; k++) o += snprintf(h + o, sizeof(h) - o, " %" PRIu32, ones[k] * 100 / (n ? n : 1));
    pc_unroute();
    pc_modem_stop();
    snprintf(h + o, sizeof(h) - o, "\n");
    reply(h);
}

/* --------------------------------------------------- PARLIO RX unit */
typedef struct {
    parlio_rx_unit_handle_t unit; parlio_rx_delimiter_handle_t delim;
    volatile uint32_t prod;                /* bytes written by the GDMA (free-running, 32-bit: atomic reads) */
    volatile uint32_t nodes, eofs;         /* ISR counters */
    volatile int64_t t_first, t_last;      /* esp_timer at the first / last node completion */
    volatile uint32_t prod_first, prod_last;
    uint32_t clk;
} pc_rx_t;
static pc_rx_t pc_rx;

static bool IRAM_ATTR pc_on_partial(parlio_rx_unit_handle_t u, const parlio_rx_event_data_t *e, void *arg) {
    pc_rx_t *r = (pc_rx_t *)arg; (void)u;
    int64_t t = esp_timer_get_time();
    uint32_t p = r->prod + e->recv_bytes;
    r->prod = p; r->nodes++;
    if (!r->t_first) { r->t_first = t; r->prod_first = p; }
    r->t_last = t; r->prod_last = p;
    return false;
}
static bool IRAM_ATTR pc_on_done(parlio_rx_unit_handle_t u, const parlio_rx_event_data_t *e, void *arg) {
    (void)u; (void)e; ((pc_rx_t *)arg)->eofs++; return false;
}

/* Create + enable the unit; ring = DMA target of size bytes (<= 65535: the soft delimiter's EOF length). */
static esp_err_t pc_open(uint32_t clk, unsigned size) {
    pc_rx_t *r = &pc_rx;
    memset(r, 0, sizeof(*r));
    r->clk = clk;
    parlio_rx_unit_config_t cfg = {
        .trans_queue_depth = 2, .max_recv_size = size, .dma_burst_size = 32, .data_width = 8,
        .clk_src = PARLIO_CLK_SRC_PLL_F240M, .exp_clk_freq_hz = clk,
        .clk_in_gpio_num = -1, .clk_out_gpio_num = -1, .valid_gpio_num = -1,
    };
    for (unsigned k = 0; k < 8; k++) cfg.data_gpio_nums[k] = pc_pins[k];
    esp_err_t e = parlio_new_rx_unit(&cfg, &r->unit);
    if (e) return e;
    parlio_rx_soft_delimiter_config_t dc = {
        .sample_edge = pc_edge ? PARLIO_SAMPLE_EDGE_NEG : PARLIO_SAMPLE_EDGE_POS,
        .bit_pack_order = PARLIO_BIT_PACK_ORDER_LSB, .eof_data_len = size, .timeout_ticks = 0,
    };
    if ((e = parlio_new_rx_soft_delimiter(&dc, &r->delim))) { parlio_del_rx_unit(r->unit); r->unit = NULL; return e; }
    parlio_rx_event_callbacks_t cbs = { .on_partial_receive = pc_on_partial, .on_receive_done = pc_on_done };
    parlio_rx_unit_register_event_callbacks(r->unit, &cbs, r);
    if ((e = parlio_rx_unit_enable(r->unit, true))) { parlio_del_rx_delimiter(r->delim); parlio_del_rx_unit(r->unit); r->unit = NULL; return e; }
    return ESP_OK;
}
static esp_err_t pc_receive(uint8_t *buf, unsigned size, bool endless) {
    parlio_receive_config_t rc = { .delimiter = pc_rx.delim, .flags.partial_rx_en = endless };
    parlio_rx_soft_delimiter_start_stop(pc_rx.unit, pc_rx.delim, true);
    return parlio_rx_unit_receive(pc_rx.unit, buf, size, &rc);
}
static void pc_close(void) {
    pc_rx_t *r = &pc_rx;
    if (!r->unit) return;
    parlio_rx_soft_delimiter_start_stop(r->unit, r->delim, false);
    parlio_rx_unit_disable(r->unit);
    parlio_del_rx_delimiter(r->delim);
    parlio_del_rx_unit(r->unit);
    r->unit = NULL;
}

/* Bank 1 (the dump window) is free while the dump does not own it: ring / snapshot buffer there (no heap). */
#define PC_BANK1 ((uint8_t *)0x40820000u)
#define PC_BANK1_SIZE 131072u
static bool pc_use_bank1(void) { return !(pc_modem_flags & 2); }

/* One finite snapshot of n bytes with the given line map into buf (bank 1 or heap). */
static esp_err_t pc_snap(uint8_t *buf, unsigned n, const uint8_t *map, unsigned div, int64_t *t0) {
    memset(buf, 0xee, n);
    pc_modem_start(div);
    pc_route(map);
    esp_err_t e = pc_open(40000000, n);
    if (!e) {
        e = pc_receive(buf, n, false);
        if (!e) e = parlio_rx_unit_wait_all_done(pc_rx.unit, 200);
    }
    if (t0) *t0 = pc_rx.t_first;
    pc_close();
    pc_unroute();
    pc_modem_stop();
    return e;
}

/* ------------------------------------------- level check (PLSB AUTO) */
/* Two 16 KB snapshots of I[9:2] and Q[9:2] (8 lines each); peak = 99.9 % point of |x| (incl. DC, LSB);
 * window = the lowest lsb (2..6) with 7.5 * 2^lsb >= 1.15 * peak, so the 4-bit codes neither wrap nor waste range. */
static bool pc_level_robust;      /* set by the VFM run: window from the median amplitude (see below) */
static unsigned pc_level(unsigned *peak_lsb) {
    uint8_t *buf = pc_use_bank1() ? PC_BANK1 : heap_caps_malloc(16384, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    if (!buf) { *peak_lsb = 0; return 6; }
    uint32_t h[129]; memset(h, 0, sizeof(h));
    for (unsigned c = 0; c < 2; c++) {
        uint8_t m[8]; for (unsigned k = 0; k < 8; k++) m[k] = (uint8_t)(c * 10 + 2 + k);
        if (pc_snap(buf, 16384, m, 0, NULL)) continue;
        for (unsigned j = 0; j < 16384; j++) { int v = (int8_t)buf[j]; h[v < 0 ? -v : v]++; }
    }
    if (!pc_use_bank1()) free(buf);
    uint32_t tot = 0, acc = 0; for (unsigned k = 0; k <= 128; k++) tot += h[k];
    unsigned pk = 128, med = 0; bool have_med = false;
    for (unsigned k = 0; k <= 128; k++) {
        acc += h[k];
        if (!have_med && acc * 2ull >= tot) { med = k; have_med = true; }
        if (acc * 1000ull >= tot * 999ull) { pk = k; break; }
    }
    unsigned peak = pk * 4 + 2;                                  /* LSB of the 10-bit word */
    /* VFM (pc_level_robust): the FM carrier is always there, bursts (Wi-Fi at 2.4 GHz) are not - a burst in the
     * snapshot made the 99.9 % point pick lsb 6 for a 14-90 LSB carrier (137 relocks in 60 s).  Constant envelope:
     * median |x| of one component ~ 0.7 A  ->  peak estimate 2.2 x median (incl. noise margin). */
    if (pc_level_robust) { unsigned pm = (med * 4 + 2) * 22 / 10; if (pm < peak) peak = pm; }
    unsigned lsb = 2;
    while (lsb < 6 && (15u << lsb) < peak * 23u / 10u) lsb++;    /* 7.5 * 2^lsb >= 1.15 * peak */
    *peak_lsb = peak;
    return lsb;
}

/* ------------------------------------------------- PCAP: one snapshot */
/* PCAP <n> [<div> [<where>]] -> PDATA n crc t0_us lsb nodes + n bytes (current PMAP; PLSB n sets the map, AUTO measures) */
static void pc_capture(unsigned n, unsigned div, unsigned where) {
    bool heap = where == 1 || !pc_use_bank1();
    uint8_t *buf = heap ? heap_caps_aligned_alloc(64, n, MALLOC_CAP_DMA | MALLOC_CAP_8BIT) : PC_BANK1;
    if (!buf) { reply("ERR pcap_memory\n"); return; }
    int64_t t0 = 0;
    esp_err_t e = pc_snap(buf, n, pc_map, div, &t0);
    if (e) { char m[48]; snprintf(m, sizeof(m), "ERR pcap %d\n", (int)e); reply(m); if (heap) free(buf); return; }
    uint32_t crc = esp_rom_crc32_le(0, buf, n);
    char h[96]; snprintf(h, sizeof(h), "PDATA %u %08" PRIx32 " %" PRId64 " %d %" PRIu32 "\n", n, crc, t0, pc_lsb, pc_rx.nodes);
    send_bytes(h, strlen(h)); send_bytes(buf, n);
    if (heap) free(buf);
}

/* --------------------------------------------- continuous ring engine */
/* The ring (PE_RING bytes, 6 blocks of PE_BLK) is written by the GDMA without pause.  pe_next() hands out the
 * next complete block in place (no copy); if the consumer fell more than the ring minus one block behind, it
 * jumps to the newest complete block and reports the skipped bytes as gap (exact, counted in bytes = samples).
 * pe_done() checks afterwards that the producer did not overwrite the block while it was being processed. */
#define PE_RING 57344u
#define PE_BLK 8192u
typedef struct {
    uint8_t *ring; unsigned lsb, peak;
    uint32_t cons;                  /* bytes consumed or skipped (32-bit, same wrap as pc_rx.prod) */
    uint64_t cons64; unsigned ri;   /* 64-bit total, ring offset of the next block */
    uint32_t blocks, overruns, late; uint64_t lost; uint32_t maxlag;
    uint64_t work_cyc; int64_t t_start, t_end;
} pe_t;
static struct { uint8_t lsb0, hold; uint32_t chg, pos, blk[7]; } pc_ws;   /* adaptive window of the last run (pc_win_step) */
static pe_t pe_last; static bool pe_have;

static unsigned pc_dccal = 1;     /* PDC: hardware DC correction (dc_cal.h) before every PARLIO run (MANUAL gain only) */
/* During a run the Wi-Fi MAC must not hand received frames to the driver task (it preempts the main task for
 * long enough to overrun the ring on a busy 2.4 GHz channel): promiscuous filter 0 (idea: C5VRX), restored after. */
static wifi_promiscuous_filter_t pe_filter_saved; static bool pe_filter_have;
static void pe_quiet_wifi(bool on) {
    if (on) {
        pe_filter_have = esp_wifi_get_promiscuous_filter(&pe_filter_saved) == ESP_OK;
        wifi_promiscuous_filter_t f = { .filter_mask = 0 };
        (void)esp_wifi_set_promiscuous_filter(&f);
    } else if (pe_filter_have) { (void)esp_wifi_set_promiscuous_filter(&pe_filter_saved); pe_filter_have = false; }
}
static esp_err_t pe_start(pe_t *e) {
    memset(e, 0, sizeof(*e));
    pe_quiet_wifi(true);
    if (pc_dccal) dc_calibrate();   /* DC eats the 4-bit window: measured 30-43 ADC8 counts at 5 GHz / gain 60 -> < 0.5 */
    e->lsb = pc_lsb >= 0 ? (unsigned)pc_lsb : pc_level(&e->peak);
    memset(&pc_ws, 0, sizeof(pc_ws)); pc_ws.lsb0 = (uint8_t)e->lsb;
    if (pc_lsb < 0) { pc_last_lsb = e->lsb; pc_last_peak = e->peak; }
    e->ring = pc_use_bank1() ? PC_BANK1 : heap_caps_aligned_alloc(64, PE_RING, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    if (!e->ring) return ESP_ERR_NO_MEM;
    uint8_t m[8]; pc_map_window(m, e->lsb);
    pc_modem_start(0);
    pc_route(m);
    esp_err_t r = pc_open(40000000, PE_RING);
    if (!r) r = pc_receive(e->ring, PE_RING, true);
    if (r) { pc_close(); pc_unroute(); pc_modem_stop(); pe_quiet_wifi(false); if (!pc_use_bank1()) free(e->ring); e->ring = NULL; }
    e->t_start = esp_timer_get_time();
    return r;
}
/* Next block or NULL (timeout).  *gap = bytes skipped before it, *t16 = time of its first byte in 1/16 us. */
static const uint8_t *pe_next(pe_t *e, uint32_t *gap, int64_t *t16) {
    int64_t lim = esp_timer_get_time() + 100000;
    while ((uint32_t)(pc_rx.prod - e->cons) < PE_BLK) { ring_pump(); if (esp_timer_get_time() > lim) return NULL; }
    uint32_t lag = pc_rx.prod - e->cons; *gap = 0;
    if (lag > e->maxlag) e->maxlag = lag;
    if (lag > PE_RING - PE_BLK) {                       /* lapped: skip to the newest complete block */
        uint32_t skip = (lag / PE_BLK - 1) * PE_BLK;
        e->cons += skip; e->cons64 += skip; e->ri = (e->ri + skip) % PE_RING;
        *gap = skip; e->lost += skip; e->overruns++;
    }
    const uint8_t *x = e->ring + e->ri;
    *t16 = pc_rx.t_first * 16 + ((int64_t)e->cons64 - (int64_t)pc_rx.prod_first) * 2 / 5;   /* 40 bytes per us */
    e->cons += PE_BLK; e->cons64 += PE_BLK; e->ri = (e->ri + PE_BLK) % PE_RING; e->blocks++;
    return x;
}
/* After processing the block from pe_next: was it overwritten meanwhile? */
static void pe_done(pe_t *e) { if ((uint32_t)(pc_rx.prod - (e->cons - PE_BLK)) > PE_RING) e->late++; }
static void pe_stop(pe_t *e) {
    e->t_end = esp_timer_get_time();
    pc_close(); pc_unroute(); pc_modem_stop();
    pe_quiet_wifi(false);
    if (e->ring && !pc_use_bank1()) free(e->ring);
    e->ring = NULL;
    pe_last = *e; pe_have = true;
}

/* Adaptive window (PWIN 1, VFM runs): the receiver noise floor is ~2 LSB (10-bit, measured without a carrier), so
 * a fixed window set for a strong carrier (lsb 4: 16 LSB per code) turns a 15 dB fade into one or two codes, where
 * the quantisation noise (4.6 LSB rms) takes the picture and the sync (simulated NTSC, tests: the fixed window loses
 * the lock below ~16 dB carrier/noise floor, the adaptive one holds it down to ~7 dB).  The phase of a code cell
 * does not depend on the window, so no table changes: only the GPIO matrix routes other ADC bits.  Measured on
 * every 256th byte of every 4th block the CPU has just processed: a byte of the ring costs ~20 cycles while the GDMA
 * writes it (every 32nd byte of every block: 0.6 cycles per byte live, 30 % of the lines to the governor; every
 * 64th of every 2nd: ~0.17, still 8-11 %): mean squared radius R^2 (codes, cell centres) and the codes at a
 * window edge (-8 or 7, I and Q counted apart).  One bit coarser when R > 6.6 or > 1 of 64 codes at an edge
 * (wrapping data looks uniform: R ~6.5, 1/8 at an edge); one bit finer when R < 2.5 and none at an edge (2R < 5).
 * After a change the next decision waits for data captured after it (two blocks past the change position). */
#ifndef PC_WIN_MIN
#define PC_WIN_MIN 1u
#endif
static unsigned pc_win = 1;                                  /* PWIN */
/* per nibble (code n, i = n - 16 above 7): (2i + 1)^2 | at a window edge (i -8 or 7) << 20 (flash, no BSS) */
static const uint32_t pc_wlut[16] = { 1, 9, 25, 49, 81, 121, 169, 225 | 1u << 20, 225 | 1u << 20, 169, 121, 81, 49, 25, 9, 1 };
static void pc_win_step(pe_t *e, const uint8_t *x) {
    pc_ws.blk[e->lsb]++;
    if (!pc_win) return;
    if (pc_ws.hold) { if ((int32_t)(e->cons - pc_ws.pos) < (int32_t)(2 * PE_BLK)) return; pc_ws.hold = 0; }
    if (e->blocks & 3) return;                           /* every 4th block, 32 bytes */
    uint32_t a = 0;
    for (unsigned j = 0; j < PE_BLK; j += 256) { const unsigned b = x[j]; a += pc_wlut[b & 15] + pc_wlut[b >> 4]; }
    const uint32_t r2 = a & 0xfffffu, ext = a >> 20;    /* r2 / 128 = mean R^2 */
    unsigned l = e->lsb;
    if ((r2 > 44u * 128 || ext > 1) && l < 6) l++;
    else if (r2 < 800u && !ext && l > PC_WIN_MIN) l--;
    else return;
    e->lsb = l; pc_ws.chg++; pc_ws.hold = 1; pc_ws.pos = pc_rx.prod;
    uint8_t m[8]; pc_map_window(m, l);
    for (unsigned k = 0; k < 8; k++) if (pc_pins[k] >= 0) esp_rom_gpio_connect_out_signal(pc_pins[k], MODEM_DIAG0_IDX + m[k], false, false);
}

/* Any line from the host stops a run (STOP). */
static bool pc_poll_stop(void) { char l[48]; return burst_serial_poll_run_line(l, sizeof(l)); }

/* Boxcar 16 -> one dump-format word per 16 bytes (2.5 MS/s): I, Q = 2 * sum of the 16 codes as (2k + 1), i.e. +-480,
 * which equals the 10-bit LSB scale for the window lsb 6.  SWAR on four 32-bit loads: xor 0x8 turns the signed
 * nibble k into k + 8 (0..15); the byte lanes are summed in parallel (each <= 60) and folded with one multiply
 * (total <= 240 < 256).  ~37 instructions per 16 bytes (measured with STREAM, STREAMSTAT "capture"). */
static void pc_box16(const uint8_t *x, unsigned nw, uint32_t *w) {
    const uint32_t *p = (const uint32_t *)x; const uint32_t M = 0x0f0f0f0fu, X = 0x88888888u;
    for (unsigned j = 0; j < nw; j++, p += 4) {
        uint32_t a = p[0] ^ X, b = p[1] ^ X, c = p[2] ^ X, d = p[3] ^ X;
        uint32_t lo = (a & M) + (b & M) + (c & M) + (d & M);
        uint32_t hi = ((a >> 4) & M) + ((b >> 4) & M) + ((c >> 4) & M) + ((d >> 4) & M);
        int32_t si = (int32_t)((lo * 0x01010101u) >> 24), sq = (int32_t)((hi * 0x01010101u) >> 24);
        w[j] = ((uint32_t)(4 * si - 480) & 1023u) | (((uint32_t)(4 * sq - 480) & 1023u) << 10);
    }
}

/* --------------------------------------- PRUN: endless ring, rate check */
/* PRUN <seconds> [<ring>]: infinite transaction into the ring; the CPU follows the producer and touches every word
 * (running XOR, like a consumer).  Once a second "PST t_us bytes nodes eofs overruns ppm xor"; END compares the
 * bytes received between the first and last node completion with 40 MHz x elapsed (a stall of k clocks at every
 * ring wrap would show as -k/ring).  The rest of bank 1 is filled with a pattern before and checked after
 * (does the free-running dump engine write bank 1 while the CPU owns it?). */
static void pc_run(unsigned seconds, unsigned ring) {
    if (ring < 4096 || ring > 65532 || (ring & 3)) { reply("ERR prun_ring\n"); return; }
    bool b1 = pc_use_bank1();
    uint8_t *buf = b1 ? PC_BANK1 : heap_caps_aligned_alloc(64, ring, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    if (!buf) { reply("ERR prun_memory\n"); return; }
    uint32_t *guard = (uint32_t *)(PC_BANK1 + ((ring + 63) & ~63u)); unsigned ng = b1 ? (PC_BANK1_SIZE - ((ring + 63) & ~63u)) / 4 : 0;
    for (unsigned j = 0; j < ng; j++) guard[j] = 0x5a5aa5a5u ^ j;
    uint8_t m[8]; if (pc_lsb >= 0) pc_map_window(m, (unsigned)pc_lsb); else memcpy(m, pc_map, 8);
    pc_modem_start(0);
    pc_route(m);
    esp_err_t e = pc_open(40000000, ring);
    if (!e) e = pc_receive(buf, ring, true);
    if (e) { pc_close(); pc_unroute(); pc_modem_stop(); char t[48]; snprintf(t, sizeof(t), "ERR prun %d\n", (int)e); reply(t); if (!b1) free(buf); return; }
    char h[200];
    snprintf(h, sizeof(h), "OK PRUN %u %u %u\n", 40000000u, ring, seconds);
    reply(h);
    uint32_t cons = 0, over = 0, x = 0; uint64_t tot = 0;
    int64_t tend = esp_timer_get_time() + (int64_t)seconds * 1000000, tnext = esp_timer_get_time() + 1000000;
    const char *why = "time";
    while (esp_timer_get_time() < tend) {
        uint32_t p = pc_rx.prod;
        if ((uint32_t)(p - cons) > ring) { over++; tot += p - cons; cons = p; }      /* producer lapped the consumer */
        while (cons != p) {                                                           /* consume in place */
            unsigned off = (unsigned)(tot % ring), k = p - cons;
            if (k > ring - off) k = ring - off;
            const uint32_t *w = (const uint32_t *)(buf + off);
            for (unsigned j = 0; j + 4 <= k; j += 4) x ^= w[j >> 2];
            cons += k; tot += k;
        }
        if (esp_timer_get_time() >= tnext) {
            tnext += 1000000;
            int64_t dt = pc_rx.t_last - pc_rx.t_first; uint32_t db = pc_rx.prod_last - pc_rx.prod_first;
            double ppm = dt > 0 ? ((double)db / ((double)dt * 40.0) - 1.0) * 1e6 : 0;
            snprintf(h, sizeof(h), "PST %" PRId64 " %" PRIu64 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %.2f %08" PRIx32 "\n", esp_timer_get_time(), tot, pc_rx.nodes, pc_rx.eofs, over, ppm, x);
            reply(h);
        }
        char l[48]; if (burst_serial_poll_run_line(l, sizeof(l))) { why = "stop"; break; }
    }
    /* bytes between first and last node completion: 64-bit from the 32-bit counters (< 107 s per wrap of 2^32) */
    int64_t dt = pc_rx.t_last - pc_rx.t_first;
    double d32 = (double)(uint32_t)(pc_rx.prod_last - pc_rx.prod_first);
    double db = d32 + 4294967296.0 * floor(((double)dt * 40.0 - d32) / 4294967296.0 + 0.5);
    pc_close(); pc_unroute(); pc_modem_stop();
    unsigned bad = 0; for (unsigned j = 0; j < ng; j++) bad += guard[j] != (0x5a5aa5a5u ^ j);
    double exp_b = (double)dt * 40.0;
    snprintf(h, sizeof(h), "END PRUN %" PRIu64 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRId64 " %.0f %.0f %.3f guard %u/%u %s\n", tot, pc_rx.nodes, pc_rx.eofs, over, dt, db, exp_b,
             exp_b > 0 ? (db / exp_b - 1.0) * 1e6 : 0.0, bad, ng, why);
    burst_serial_drain_stop();
    reply(h);
    if (!b1) free(buf);
}

/* ------------------------------------------------------------ commands */
static void pc_stat(void) {
    char h[448];
    if (!pe_have) { reply("PSTAT none\n"); return; }
    const pe_t *e = &pe_last; double sec = (e->t_end - e->t_start) * 1e-6, tot = (double)e->cons64;
    snprintf(h, sizeof(h), "PSTAT blocks %" PRIu32 " bytes %" PRIu64 " lost %" PRIu64 " overruns %" PRIu32 " late %" PRIu32 " duty %.4f maxlag %" PRIu32
             " lsb %u peak %u sec %.2f rate %.0f cpb %.2f\n", e->blocks, e->cons64, e->lost, e->overruns, e->late, tot > 0 ? 1.0 - (double)e->lost / tot : 0.0, e->maxlag,
             e->lsb, e->peak, sec, sec > 0 ? tot / sec : 0.0, e->blocks ? (double)e->work_cyc / ((double)e->blocks * PE_BLK) : 0.0);
    if (pc_ws.chg || pc_ws.blk[pc_ws.lsb0]) {   /* VFM: the adaptive window (blocks per lsb 0..6) */
        size_t o = strlen(h) - 1;
        snprintf(h + o, sizeof(h) - o, " win %u lsb0 %u changes %" PRIu32 " blocks_per_lsb %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 "\n",
                 pc_win, pc_ws.lsb0, pc_ws.chg, pc_ws.blk[0], pc_ws.blk[1], pc_ws.blk[2], pc_ws.blk[3], pc_ws.blk[4], pc_ws.blk[5], pc_ws.blk[6]);
    }
    reply(h);
}
static bool pc_command(char *line) {
    unsigned a[8]; char x;
    if (sscanf(line, "PPINS %u %u %u %u %u %u %u %u %c", &a[0], &a[1], &a[2], &a[3], &a[4], &a[5], &a[6], &a[7], &x) == 8) {
        for (unsigned k = 0; k < 8; k++) if (a[k] > 28 || (a[k] >= 11 && a[k] <= 22)) { reply("ERR ppins\n"); return true; }
        for (unsigned k = 0; k < 8; k++) pc_pins[k] = (int8_t)a[k];
        reply("OK\n"); return true;
    }
    if (sscanf(line, "PMAP %u %u %u %u %u %u %u %u %c", &a[0], &a[1], &a[2], &a[3], &a[4], &a[5], &a[6], &a[7], &x) == 8) {
        for (unsigned k = 0; k < 8; k++) if (a[k] > 31) { reply("ERR pmap\n"); return true; }
        for (unsigned k = 0; k < 8; k++) pc_map[k] = (uint8_t)a[k];
        reply("OK\n"); return true;
    }
    if (!strcmp(line, "PLSB AUTO")) { pc_lsb = -1; reply("OK\n"); return true; }
    if (sscanf(line, "PLSB %u %c", &a[0], &x) == 1 && a[0] <= 6) { pc_lsb = (int)a[0]; pc_map_window(pc_map, a[0]); reply("OK\n"); return true; }
    if (!strcmp(line, "PLEVEL?")) {
        unsigned pk, l = pc_level(&pk); char h[48]; snprintf(h, sizeof(h), "PLEVEL %u %u\n", l, pk); reply(h); return true;
    }
    if (!strcmp(line, "PCFG?")) {
        char h[200];
        snprintf(h, sizeof(h), "PCFG pins %d %d %d %d %d %d %d %d map %u %u %u %u %u %u %u %u drive %u modem %u lsb %d edge %u\n", pc_pins[0], pc_pins[1], pc_pins[2], pc_pins[3],
                 pc_pins[4], pc_pins[5], pc_pins[6], pc_pins[7], pc_map[0], pc_map[1], pc_map[2], pc_map[3], pc_map[4], pc_map[5], pc_map[6], pc_map[7], pc_drive, pc_modem_flags,
                 pc_lsb, pc_edge);
        reply(h); return true;
    }
    if (sscanf(line, "PDRIVE %u %c", &a[0], &x) == 1 && a[0] <= 3) { pc_drive = a[0]; reply("OK\n"); return true; }
    if (sscanf(line, "PDC %u %c", &a[0], &x) == 1 && a[0] <= 1) { pc_dccal = a[0]; reply("OK\n"); return true; }
    if (sscanf(line, "PWIN %u %c", &a[0], &x) == 1 && a[0] <= 1) { pc_win = a[0]; reply("OK\n"); return true; }
    if (sscanf(line, "PEDGE %u %c", &a[0], &x) == 1 && a[0] <= 1) { pc_edge = a[0]; reply("OK\n"); return true; }
    if (sscanf(line, "PMODEM %u %c", &a[0], &x) == 1 && a[0] <= 7) { pc_modem_flags = a[0]; reply("OK\n"); return true; }
    if (!strcmp(line, "PSTAT?")) { pc_stat(); return true; }
    if (!strncmp(line, "PDIAG", 5)) {
        unsigned n = 20000, div = 0; int m = sscanf(line, "PDIAG %u %u %c", &n, &div, &x);
        if (m > 2 || n < 100 || n > 1000000 || div > 5) { reply("ERR pdiag\n"); return true; }
        pc_diag_scan(n, div); return true;
    }
    if (!strncmp(line, "PCAP ", 5)) {
        unsigned n = 0, div = 0, where = 0;
        int m = sscanf(line, "PCAP %u %u %u %c", &n, &div, &where, &x);
        if (m < 1 || m > 3 || n < 256 || n > 65532 || (n & 3) || div > 5) { reply("ERR pcap_args\n"); return true; }
        pc_capture(n, div, where); return true;
    }
    if (!strncmp(line, "PRUN ", 5)) {
        unsigned sec = 0, ring = PE_RING;
        int m = sscanf(line, "PRUN %u %u %c", &sec, &ring, &x);
        if (m < 1 || m > 2 || !sec || sec > 3600) { reply("ERR prun_args\n"); return true; }
        pc_run(sec, ring); return true;
    }
    return false;
}
/* STREAM on the gap-free PARLIO ring (STRSRC 1).  Each 8192-byte block (40 MS/s,
 * 4+4 bit) is boxcar-summed by 16 (pc_box16) into 512 dump-format words at 2.5 MS/s, then CIC3 (R1) + DC blocker /
 * NCO + FIR (R2) exactly as stream_run; FIR outputs are collected across blocks into frames of >= 768 samples (or
 * 20 ms).  Same protocol as STREAM: "OK STREAM rate bits 2500000 R1 R2 taps 512", "BLK ...", gap_in in 2.5 MS/s
 * samples (0 unless the ring overran).  Level: 10-bit LSB units for the window lsb 6, 2^(6-lsb) higher below. */
static bool stream_run_p8(unsigned bits, unsigned R1, unsigned R2, int32_t offset_hz, uint64_t limit, bool dcblock) {
    dsp_init_tables();
    memset(st_cyc, 0, sizeof(st_cyc)); st_blocks = 0;
    static cic3_t cic; static firdec_t *fd; static pe_t pe;
    const unsigned words = PE_BLK / 16, fin = 2500000u, fm = fin / R1, out_rate = fm / R2, cap = 1024 + 160;
    uint32_t *cbuf = heap_caps_malloc(words * 4, MALLOC_CAP_8BIT);
    int32_t *mid = heap_caps_malloc((words + 8) * 2 * 4, MALLOC_CAP_8BIT), *outb = heap_caps_malloc(cap * 2 * 4, MALLOC_CAP_8BIT);
    uint8_t *pl = heap_caps_malloc(cap * 4, MALLOC_CAP_8BIT);
    fd = heap_caps_malloc(sizeof(firdec_t), MALLOC_CAP_8BIT);
    bool ring = cbuf && mid && outb && pl && fd && ring_open();
    if (!ring) {
        free(cbuf); free(mid); free(outb); free(pl); free(fd);
        char e[64]; snprintf(e, sizeof(e), "ERR stream_memory %u\n", (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)); reply(e); return false;
    }
    unsigned gbits = 0; while ((1u << gbits) < R1 * R1 * R1) gbits++;
    unsigned taps = 16 * R2 + 1; if (taps > 129) taps = 129;
    fir_design(taps, 0.5f / R2, 7.0f);
    unsigned warm = taps / R2 + 2;
    uint32_t ph = 0, dph = (uint32_t)(int32_t)llroundf((float)offset_hz / fm * 4294967296.0f);
    int32_t dci = 0, dcq = 0;
    memset(&cic, 0, sizeof(cic)); cic.R = R1; cic.sh = gbits + 9 > 14 ? gbits + 9 - 14 : 0;
    memset(fd, 0, sizeof(*fd)); fd->R = R2;
    char h[160];
    if (pe_start(&pe)) { ring_close(); free(cbuf); free(mid); free(outb); free(pl); free(fd); reply("ERR stream_parlio\n"); return false; }
    snprintf(h, sizeof(h), "OK STREAM %u %u %u %u %u %u %u\n", out_rate, bits, fin, R1, R2, taps, words);
    reply(h);
    uint64_t out_idx = 0, produced = 0; uint32_t seq = 0, overruns = 0, pending_gap = 0; unsigned nacc = 0;
    int64_t frame_t = 0, frame_wall = 0;
    const char *why = "stop";
    int64_t last_progress = esp_timer_get_time(); unsigned last_tail = 0;
    for (;;) {
        uint32_t c0 = esp_cpu_get_cycle_count(), gb; int64_t t16;
        const uint8_t *x = pe_next(&pe, &gb, &t16);
        if (!x) { why = "capture_error"; break; }
        pc_box16(x, words, cbuf);
        pe_done(&pe);
        uint32_t c1 = esp_cpu_get_cycle_count(); st_cyc[0] += c1 - c0;
        uint32_t gap_in = gb / 16;
        if (gap_in) ph += (uint32_t)(((int64_t)(int32_t)dph * gap_in) / R1);   /* NCO phase-coherent across a gap */
        pending_gap += gap_in;
        int64_t blk_t0 = t16 / 16;
        uint32_t i0 = (R1 - cic.k - 1) + R1 * (R2 - fd->k - 1);               /* input index of this block's first output */
        unsigned k = cic3_run(&cic, cbuf, words, mid);
        for (unsigned j = 0; j < k; j++) {
            int32_t I = mid[2 * j], Q = mid[2 * j + 1];
            if (dcblock) { dci += ((I << 8) - dci) >> 10; dcq += ((Q << 8) - dcq) >> 10; I -= dci >> 8; Q -= dcq >> 8; }
            if (dph) {
                int32_t cs = sin_tab[((ph >> 22) + 256) & 1023], sn = sin_tab[ph >> 22];
                int32_t I2 = (I * cs - Q * sn) >> 14, Q2 = (I * sn + Q * cs) >> 14; I = I2; Q = Q2; ph += dph;
            }
            mid[2 * j] = I; mid[2 * j + 1] = Q;
        }
        uint32_t c2 = esp_cpu_get_cycle_count(); st_cyc[1] += c2 - c1;
        unsigned n = firdec_run(fd, mid, k, outb + 2 * nacc);
        if (!nacc && n) { frame_t = blk_t0 + (int64_t)i0 * 1000000 / fin; frame_wall = esp_timer_get_time(); }
        nacc += n;
        uint32_t c3 = esp_cpu_get_cycle_count(); st_cyc[2] += c3 - c2;
        if (nacc >= 768 || (nacc && esp_timer_get_time() - frame_wall > 20000)) {
            unsigned skip = produced < warm ? (unsigned)(warm - produced < nacc ? warm - produced : nacc) : 0;
            produced += nacc;
            pending_gap += skip * R1 * R2;
            unsigned m = nacc - skip;
            if (limit && out_idx + m > limit) m = (unsigned)(limit - out_idx);
            unsigned bytes = m * (bits / 4);
            for (unsigned j = 0; j < m; j++) {
                int32_t I = outb[2 * (j + skip)], Q = outb[2 * (j + skip) + 1];
                if (bits == 16) {
                    I = I > 32767 ? 32767 : I < -32768 ? -32768 : I; Q = Q > 32767 ? 32767 : Q < -32768 ? -32768 : Q;
                    ((int16_t *)pl)[2 * j] = I; ((int16_t *)pl)[2 * j + 1] = Q;
                } else {
                    I >>= 7; Q >>= 7;
                    ((int8_t *)pl)[2 * j] = I > 127 ? 127 : I < -128 ? -128 : I; ((int8_t *)pl)[2 * j + 1] = Q > 127 ? 127 : Q < -128 ? -128 : Q;
                }
            }
            int64_t t_first = frame_t + (int64_t)skip * R1 * R2 * 1000000 / fin;
            if (m) {
                uint32_t crc = esp_rom_crc32_le(0, pl, bytes);
                int hl = snprintf(h, sizeof(h), "BLK %" PRIu32 " %" PRIu64 " %u %08" PRIx32 " %" PRId64 " %" PRIu32 "\n", seq, out_idx, m, crc, t_first, pending_gap);
                if (!ring_frame(h, hl, pl, bytes)) overruns++;   /* transport too slow: frame dropped, seq/idx gap */
                seq++; out_idx += m; pending_gap = 0;
            }
            nacc = 0;
            st_cyc[3] += esp_cpu_get_cycle_count() - c3;
            if (limit && out_idx >= limit) { why = "limit"; break; }
        }
        ring_pump();
        uint32_t c4 = esp_cpu_get_cycle_count();
        st_cyc[4] += c4 - c0; pe.work_cyc += c4 - c0; st_blocks++;
        if (pc_poll_stop()) break;
        if (st_tail != last_tail || !ring_used()) { last_tail = st_tail; last_progress = esp_timer_get_time(); }
        if (esp_timer_get_time() - last_progress > 2000000) { why = "stalled"; break; }
    }
    pe_stop(&pe);
    ring_close();
    snprintf(h, sizeof(h), "END STREAM %" PRIu32 " %" PRIu64 " %" PRIu64 " %" PRIu32 " %s\n", seq, out_idx, pe.lost / 16, overruns, why);
    burst_serial_drain_stop();
    reply(h);
    free(cbuf); free(mid); free(outb); free(pl); free(fd);
    return true;
}

/* VFM on the gap-free PARLIO path (VFMSRC 1, default).  Same commands and
 * frames as vfm_run, so the app needs no change.  Differences: "OK VFM" reports fin 20000000 (the bins have the
 * 20 MS/s scale) and words = PE_BLK (bytes per block at 40 MS/s); gap_in / lost_in are bytes (= 40 MS/s samples,
 * 0 unless the ring overran); one VFL frame per PFR blocks (0.82 ms) to keep the header overhead low; a full USB
 * ring drops the frame (counted as overrun) instead of pausing the receiver. */
#ifndef ESPSOUP_VFM_PARLIO_DEFAULT
#if defined(C5_VFM_BS)
#define ESPSOUP_VFM_PARLIO_DEFAULT 2   /* pitscope-c5: the BitScrambler discriminator (falls back to 1 if it fails) */
#else
#define ESPSOUP_VFM_PARLIO_DEFAULT 1
#endif
#endif
static unsigned vfm_src = ESPSOUP_VFM_PARLIO_DEFAULT;   /* VFMSRC: 2 = PARLIO + BitScrambler, 1 = PARLIO, 0 = dump engine */
static unsigned vfz_mode;                                /* VFMZ: 1 = compressed line records (VFZ frames, see vfz_enc) */
static uint32_t vfm_lagh[8]; static uint16_t vfm_fmin;
/* last VFM run, per block, in 1/4-block CPU budgets (6 cycles per byte: 49152 cycles), bins <1/4 .. <1, <1.25, <1.5,
 * <2, more: [0] vf_block_p8 (discriminator, sync, slicer, encoder), [1] frame output, [2] the time outside the loop
 * body when the next block was already complete (no waiting: BitScrambler handover and diagnostics, interrupts);
 * vfm_tmax: the largest of each */
static uint32_t vfm_th[3][8], vfm_tmax[3];
static inline void vfm_tadd(unsigned i, uint32_t cyc) {
    const uint32_t q = cyc / (PE_BLK * 6 / 4);
    vfm_th[i][q < 4 ? q : q < 5 ? 4 : q < 6 ? 5 : q < 8 ? 6 : 7]++;
    if (cyc > vfm_tmax[i]) vfm_tmax[i] = cyc;
}   /* last VFM run: ring backlog after each block (1/2-block bins, last = more), lowest slice fraction */
#define PFR 4u
/* VFMCOLOR: automatic colour line rate.  Colour every n-th line, n not a multiple of 3, 5 or 7, so that n and the
 * frame length (625 = 5^4, 525 = 3 * 5^2 * 7) are coprime and the coloured lines move by one line per frame (every
 * line gets colour within n frames).  The governor (below) follows the PARLIO ring backlog (CPU) and the dropped colour
 * records (USB budget). */
static unsigned vc_next_every(unsigned n, int dir) {
    do { n = dir > 0 ? n + 1 : n - 1; } while (n > 1 && (n % 3 == 0 || n % 5 == 0 || n % 7 == 0));
    return n;
}
#define VC_EVERY_MIN 2u
#define VC_EVERY_MAX 64u

#if defined(C5_VFM_BS)
/* VFMSRC 2 (every C5 build, the default): the FM discriminator runs in the BitScrambler (bs_vfdisc.bsasm),
 * the CPU keeps the line logic.  Pipeline: while the CPU processes block k, the BitScrambler converts block k + 1
 * (8 KB in -> 2048 phase steps out); vbs_next() hands out block k with s->bsd = its steps. */
#include "bs_loop.h"
BITSCRAMBLER_PROGRAM(vbs_prog, "bs_vfdisc");
#define VBS_OUT (PE_BLK / 4 + 64u)
typedef struct {
    bitscrambler_handle_t h; uint8_t *d[2]; uint32_t n;
    const uint8_t *x; uint32_t gap, cons0; int64_t t16;                         /* block in the BitScrambler */
    uint32_t errs, short_out, late; uint64_t wait_us, cpu_cyc;
    uint32_t chk, chk_bad, chk_first;                                         /* every 128th block on: steps vs CPU model */
    int16_t *sa, *sb; uint32_t sh_n, sh_bins, sh_wrap, sh_big; int64_t sh_sum; /* every 16th block on: bins vs vf_disc_p8 */
    uint8_t chk_j, sh_j;    /* next 1/8 slice (8: idle); one slice per block when the CPU is ahead (~0.1 block each) */
} vbs_t;
static vbs_t vbs_last; static bool vbs_have;
/* GDMA arbitration: all channels default to priority 0 (round robin); with the BitScrambler's two channels reading
 * and writing SRAM the PARLIO RX channel loses ~0.3 % of the samples (PSTAT rate 39.87 instead of 40.00 MS/s, FIFO
 * overflow, no gap reported).  VBSPRIO p (0..5) = priority of the PARLIO RX channel during VFMSRC 2/3 runs. */
static unsigned vbs_prio = 5; static int vbs_prio_ch = -1;
static int vbs_parlio_prio(unsigned prio) {
    for (unsigned c = 0; c < GDMA_LL_AHB_PAIRS_PER_GROUP; c++)
        if (AHB_DMA.channel[c].in.in_peri_sel.peri_in_sel_chn == SOC_GDMA_TRIG_PERIPH_PARLIO0) { ahb_dma_ll_rx_set_priority(&AHB_DMA, c, prio); return (int)c; }
    return -1;
}
static int vbs_k = 0;            /* VBSK: step window [k - 16, k + 15] sectors of 312.5 kHz (k 0: -5.0..+4.7 MHz).  Live NTSC
                                  * (R3, LO 2 MHz below): k 0 and 4 lock like the CPU, k 6 does not (noise steps below -3.1 MHz) */
static void vbs_make_lut(uint8_t *l, int k) {
    memset(l, 0, 2048);
    for (unsigned pp = 0; pp < 32; pp++)
        for (unsigned pn = 0; pn < 32; pn++) l[pp * 32 + pn] = (uint8_t)(int8_t)vf_step5(pn, pp, k);
    for (unsigned b = 0; b < 256; b++) l[1024 + b] = (uint8_t)vf_q5(vf_ptab[b]);
}
static esp_err_t vbs_open(vbs_t *v) {
    memset(v, 0, sizeof(*v));
    uint8_t *lut = heap_caps_malloc(2048, MALLOC_CAP_8BIT);
    v->d[0] = heap_caps_aligned_alloc(64, VBS_OUT, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    v->d[1] = heap_caps_aligned_alloc(64, VBS_OUT, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    v->sa = heap_caps_malloc(PE_BLK / 8 * sizeof(int16_t), MALLOC_CAP_8BIT); v->sb = heap_caps_malloc(PE_BLK / 8 * sizeof(int16_t), MALLOC_CAP_8BIT);
    esp_err_t e = lut && v->d[0] && v->d[1] && v->sa && v->sb ? ESP_OK : ESP_ERR_NO_MEM;
    if (!e) { vbs_make_lut(lut, vbs_k); e = bsl_open(&v->h, vbs_prog, lut, 2048, PE_BLK, 32); }
    free(lut);
    if (e) { free(v->d[0]); free(v->d[1]); free(v->sa); free(v->sb); v->d[0] = v->d[1] = NULL; v->sa = v->sb = NULL; }
    return e;
}
static void vbs_close(vbs_t *v) {
    if (v->h) { if (v->n) (void)bsl_wait(v->h, NULL, pdMS_TO_TICKS(5)); bitscrambler_free(v->h); v->h = NULL; }
    free(v->d[0]); free(v->d[1]); free(v->sa); free(v->sb); v->d[0] = v->d[1] = NULL; v->sa = v->sb = NULL;
    vbs_last = *v; vbs_have = true;
}
/* Next block for the CPU (the one the BitScrambler has just finished), or NULL (capture timeout). */
static const uint8_t *vbs_next(pe_t *e, vbs_t *v, vf_t *s, uint32_t *gap, int64_t *t16, uint32_t *cons0) {
    for (;;) {
        uint32_t g; int64_t t; const uint8_t *x = pe_next(e, &g, &t);
        if (!x) return NULL;
        unsigned slot = v->n & 1u; bool had = v->n > 0;
        const uint8_t *px = v->x; uint32_t pg = v->gap, pc = v->cons0; int64_t pt = v->t16;
        if (had) {
            size_t w = 0; int64_t a = esp_timer_get_time();
            if (!bsl_wait(v->h, &w, pdMS_TO_TICKS(5))) v->errs++;
            else if (w < PE_BLK / 4 + 1) v->short_out++;
            v->wait_us += esp_timer_get_time() - a;
        }
        if (bsl_start(v->h, x, PE_BLK, v->d[slot], VBS_OUT)) v->errs++;
        v->x = x; v->gap = g; v->t16 = t; v->cons0 = e->cons - PE_BLK; v->n++;
        if (had) {
            s->bsd = (const int8_t *)v->d[slot ^ 1u] + 1; *gap = pg; *t16 = pt; *cons0 = pc;
#if defined(C5_BS_PROBE)
            /* The diagnostics, a whole block each (~0.8 block of CPU), are spread over eight consecutive blocks, 1/8 of
             * each (a different part, both output buffers): with the backlog before this block < 1.5 blocks. */
            if ((v->n & 127u) == 0 && v->chk_j >= 8) v->chk_j = 0;
            if ((v->n & 15u) == 0 && v->sh_j >= 8) v->sh_j = 0;
            const bool idle_ok = (uint32_t)(pc_rx.prod - e->cons) < PE_BLK / 2;
            if (v->chk_j < 8 && idle_ok) {             /* live check: steps of px vs the CPU model */
                const unsigned j = v->chk_j++, g0 = j ? j * (PE_BLK / 32) : 1, g1 = (j + 1) * (PE_BLK / 32);
                unsigned bad = 0, first = 0, qp = vf_q5(vf_ptab[px[4 * (g0 - 1) + 3]]);
                for (unsigned g = g0; g < g1; g++) {
                    unsigned q = vf_q5(vf_ptab[px[4 * g + 3]]);
                    if (s->bsd[g] != vf_step5(q, qp, s->bsk)) { if (!bad) first = g; bad++; }
                    qp = q;
                }
                if (j == 7) v->chk++;
                if (bad) { v->chk_bad++; if (!v->chk_first) v->chk_first = first | (bad << 16) | ((slot ^ 1u) << 31); }
            }
            else if (v->sh_j < 8 && idle_ok) {         /* shadow: bins of px from the BitScrambler steps vs vf_disc_p8 */
                const unsigned j = v->sh_j++, nb = PE_BLK / 64, b0 = j * nb;
                const uint8_t *xs = px + 8 * b0;
                unsigned pa = vf_ptab[b0 ? xs[-1] : xs[3]], pb = vf_q5(pa);
                vf_disc_p8(xs, nb, vf_ptab, &pa, v->sa);
                vf_disc_bs(xs, s->bsd + 2 * b0, nb, vf_ptab, &pb, s->bsk, v->sb);
                for (unsigned b = b0 ? 0 : 1; b < nb; b++) {
                    int df = v->sb[b] - v->sa[b];
                    v->sh_sum += df; if (df > 128 || df < -128) v->sh_wrap++; else if (df > 16 || df < -16) v->sh_big++;
                }
                if (j == 7) v->sh_n++;
                v->sh_bins += nb - (b0 ? 0 : 1);
            }
            if (vfm_src == 3) s->bsd = NULL;           /* VFMSRC 3: pipeline as 2, CPU discriminator */
#else
            (void)px;
#endif
            return px;
        }
    }
}
#endif
/* VFL / VFZ frame header without snprintf (~10900 cycles for this line, VFZBENCH frame): the same text as
 * "%s %u %lld %u %u %u %08x %d %d %u[ %u]\n". */
static char *vfm_pu(char *o, uint32_t v) {
    char t[10]; unsigned n = 0;
    do { t[n++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (n) *o++ = t[--n];
    return o;
}
static char *vfm_pi(char *o, int32_t v) { if (v < 0) { *o++ = '-'; return vfm_pu(o, 0u - (uint32_t)v); } return vfm_pu(o, (uint32_t)v); }
static char *vfm_pi64(char *o, int64_t v) {
    if (v < 0) { *o++ = '-'; v = -v; }
    const uint64_t u = (uint64_t)v;
    if (u < 1000000000u) return vfm_pu(o, (uint32_t)u);
    o = vfm_pu(o, (uint32_t)(u / 1000000000u));
    uint32_t r = (uint32_t)(u % 1000000000u);
    for (int k = 8; k >= 0; k--) { o[k] = (char)('0' + r % 10u); r /= 10u; }
    return o + 9;
}
static int vfm_hdr(char *h, bool z, uint32_t seq, int64_t t_us, unsigned nl, unsigned px, uint32_t gap, uint32_t crc, int32_t tip, int32_t blank,
                   unsigned st, unsigned bytes) {
    char *o = h;
    *o++ = 'V'; *o++ = 'F'; *o++ = z ? 'Z' : 'L'; *o++ = ' ';
    o = vfm_pu(o, seq); *o++ = ' '; o = vfm_pi64(o, t_us); *o++ = ' '; o = vfm_pu(o, nl); *o++ = ' '; o = vfm_pu(o, px); *o++ = ' ';
    o = vfm_pu(o, gap); *o++ = ' ';
    for (int k = 7; k >= 0; k--) { const unsigned d = (crc >> (4 * k)) & 15u; *o++ = (char)(d < 10 ? '0' + d : 'a' + d - 10); }
    *o++ = ' '; o = vfm_pi(o, tip); *o++ = ' '; o = vfm_pi(o, blank); *o++ = ' '; o = vfm_pu(o, st);
    if (z) { *o++ = ' '; o = vfm_pu(o, bytes); }
    *o++ = '\n'; *o = 0;
    return (int)(o - h);
}
/* VFC header by hand (snprintf with a 64-bit field: ~12000 cycles, every frame with colour records) */
static int vfc_hdr(char *h, uint32_t seq, int64_t t_us, unsigned n, unsigned f4, unsigned every, uint32_t crc, unsigned step) {
    char *o = h;
    *o++ = 'V'; *o++ = 'F'; *o++ = 'C'; *o++ = ' ';
    o = vfm_pu(o, seq); *o++ = ' '; o = vfm_pi64(o, t_us); *o++ = ' '; o = vfm_pu(o, n); *o++ = ' '; o = vfm_pu(o, f4); *o++ = ' ';
    o = vfm_pu(o, every); *o++ = ' ';
    for (int k = 7; k >= 0; k--) { const unsigned d = (crc >> (4 * k)) & 15u; *o++ = (char)(d < 10 ? '0' + d : 'a' + d - 10); }
    *o++ = ' '; o = vfm_pu(o, step); *o++ = '\n'; *o = 0;
    return (int)(o - h);
}
/* The USB link drains less than the nominal rate (full speed: ~765 kB/s measured with VFM frames): a full output ring
 * loses whole frames (~22 lines in a row).  After each frame the effective rate (bucket refill and VFMZ target) is a
 * function of the ring fill, smoothed by 1/4: the base rate up to 1/4 full, falling linearly to half of it at 3/4.
 * (No accumulation: the VFMZ q follows over fields, an integrating rule wound down to half while the ring was still
 * full and over-compressed, q 17 instead of ~8.)  Equilibrium where the rate matches the link, ~1/3 full. */
static void vfm_usb_adapt(vf_t *s) {
    if (!vfm_rate0) return;
    const unsigned u = ring_used(), lo = st_ring_size / 4, hi = st_ring_size / 4 * 3;
    const uint32_t tgt = u <= lo ? vfm_rate0 : u >= hi ? vfm_rate0 / 2 : vfm_rate0 - (uint32_t)((uint64_t)(vfm_rate0 / 2) * (u - lo) / (hi - lo));
    const uint32_t r = (3u * (uint32_t)s->rate_Bps + tgt) / 4;
    s->rate_Bps = r;
    if (r < vfm_rate_min) vfm_rate_min = r;
}
static bool vfm_run_p8(vf_t *s) {
    s->fin = 20000000; s->src = 1;
    if (!vf_init(s)) { reply("ERR vfm_args\n"); return false; }
    dm_release();
    vc_t *vc = vc_cfg.nseg ? &vc_cfg : NULL; const bool cauto = vc && !vc->every;
    if (vc) {
        if (cauto) vc->every = 16;                      /* automatic: start moderate, the governor adapts within ~0.1 s */
        if (!vc_init(vc)) { reply("ERR vfm_args\n"); return false; }
    }
    const unsigned rec = VF_REC + s->px, maxl = PFR * 6, crec = vc ? VC_REC + 2 * vc->nseg : 0;
    uint8_t *tab = dm_fast_alloc(256), *out = dm_fast_alloc(maxl * rec), *cout = vc ? dm_fast_alloc(maxl * crec + 4 * VC_WT) : NULL;   /* + the colour oscillator table */
    int16_t *bins = dm_fast_alloc((VFP_KEEP + PE_BLK / 8 + 4) * sizeof(int16_t));
    vf_run_t *runs = heap_caps_malloc(384 * sizeof(vf_run_t), MALLOC_CAP_8BIT);
    uint8_t *zscr = vfz_mode ? heap_caps_malloc(VFZ_TAB * 4 + 4 * s->px + 8 + 260, MALLOC_CAP_8BIT) : NULL;   /* VFMZ table + encoder scratch */
    uint32_t *spfx = heap_caps_malloc(VF_SPFX * 4, MALLOC_CAP_8BIT);   /* fast slicer scratch (without it: the reference slicer) */
    bool ring = tab && out && bins && runs && (!vc || cout) && (!vfz_mode || zscr) && ring_open_sz(16384);
    if (!ring) {
        free(tab); free(out); free(bins); free(runs); free(cout); free(zscr); free(spfx);
        char e[64]; snprintf(e, sizeof(e), "ERR vfm_memory %u\n", (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)); reply(e); return false;
    }
    memcpy(tab, vf_ptab, 256);
    s->tab = tab; s->bins = bins; s->runs = runs; s->maxruns = 384; s->spfx = spfx; s->spfxn = spfx ? VF_SPFX : 0;
    if (vc) vc->wt = (int16_t *)(cout + maxl * crec);
    s->z = vfz_mode; s->zbuf = zscr ? zscr + VFZ_TAB * 4 + 4 * s->px + 8 : NULL;   /* (px + 1 bytes: the encoder reads x[px]) */ s->ztab = (int32_t *)zscr; memset(s->ztag, 0xff, sizeof(s->ztag)); s->zq = 0; s->zscr = zscr ? zscr + VFZ_TAB * 4 : NULL; s->zrec = NULL; s->zg = 4 << 8; s->zest = (int32_t)(VFZ_REC + s->px / 2);
    if (vc) { vc->out = cout; vc->max = maxl; vc->n = 0; s->vc = vc; }
    uint32_t c_drop_seen = 0; unsigned quiet = 0, c_fmin = 256; int32_t w_ema = 0;
    static pe_t e;
    char h[160];
    s->bsd = NULL;
#if defined(C5_VFM_BS)
    static vbs_t vb; bool bsm = vfm_src >= 2;
    s->bsk = vbs_k;
    if (bsm && vbs_open(&vb) != ESP_OK) bsm = false;   /* without the BitScrambler: the CPU discriminator (VFMSRC 1) */
#endif
    pc_level_robust = true;
    esp_err_t pe_err = pe_start(&e);
    pc_level_robust = false;
#if defined(C5_VFM_BS)
    if (bsm && !pe_err) vbs_prio_ch = vbs_parlio_prio(vbs_prio);
#endif
    if (pe_err) {
#if defined(C5_VFM_BS)
        if (bsm) vbs_close(&vb);
#endif
        ring_close(); free(tab); free(out); free(bins); free(runs); free(cout); free(zscr); free(spfx); reply("ERR vfm_parlio\n"); return false;
    }
    if (vc) {   /* colour: 4 more fields in the OK line (nseg, every or 0 = automatic, step, colour budget); own 1/8 of the USB budget */
        vc->rate = s->rate_Bps / 8;
        snprintf(h, sizeof(h), "OK VFM %u %u %u %u %u %u %u %u %u %u %u %" PRIu32 "\n", s->fin, s->D, s->px, s->std_force, s->pol_force, s->sel, s->rate_Bps, PE_BLK,
                 vc->nseg, cauto ? 0 : vc->every, vc->step, vc->rate);
        s->rate_Bps -= vc->rate;
    } else snprintf(h, sizeof(h), "OK VFM %u %u %u %u %u %u %u %u\n", s->fin, s->D, s->px, s->std_force, s->pol_force, s->sel, s->rate_Bps, PE_BLK);
    reply(h);
    uint32_t seq = 0, overruns = 0, pend_gap = 0, idle = 0; unsigned fnl = 0, fb = 0, fbytes = 0; int64_t ft_us = 0;
    int32_t lag_ema = 0; memset(vfm_lagh, 0, sizeof(vfm_lagh)); vfm_fmin = 256;
    vfm_rate0 = vfm_rate_min = s->rate_Bps;
    memset(vfm_th, 0, sizeof(vfm_th)); memset(vfm_tmax, 0, sizeof(vfm_tmax)); uint32_t c_end = 0;
    const char *why = "stop";
    int64_t last_progress = esp_timer_get_time(); unsigned last_tail = 0;
    for (;;) {
        uint32_t gap; int64_t t16;
#if defined(C5_VFM_BS)
        uint32_t cons0 = 0;
        const uint8_t *x = bsm ? vbs_next(&e, &vb, s, &gap, &t16, &cons0) : pe_next(&e, &gap, &t16);
#else
        const uint8_t *x = pe_next(&e, &gap, &t16);
#endif
        if (!x) { why = "capture_error"; break; }
        uint32_t c1 = esp_cpu_get_cycle_count();
        if (c_end) vfm_tadd(2, c1 - c_end);
        if (!fb) ft_us = t16 / 16;
        pend_gap += gap;
        fnl += vf_block_p8(s, x, PE_BLK, gap, t16, out + fbytes, maxl - fnl);
        fbytes += s->obytes;
        vfm_tadd(0, esp_cpu_get_cycle_count() - c1);
#if defined(C5_VFM_BS)
        if (bsm) { if ((uint32_t)(pc_rx.prod - cons0) > PE_RING) { e.late++; vb.late++; } vb.cpu_cyc += esp_cpu_get_cycle_count() - c1; }
        else
#endif
        pe_done(&e);
        pc_win_step(&e, x);
        {   /* CPU governor on the ring backlog after the block (the ring laps at ~5 blocks): the fraction of lines sliced
             * (sfrac/256, drops spread evenly) follows the backlog's EMA (1/8 per block, 1/256-block units): -4 above
             * 2 blocks, +16 below 1.5; a backlog above 4 blocks takes 64 at once.  Lines are dropped rather than input
             * samples (which cost the sync).  The work comes in bursts (px 128: ~11 % of the blocks over their budget),
             * and with -8 / +4 the governor shed after each burst and came back slowly: measured live (NTSC, colour,
             * VFMSRC 2, 30 s), px 128: -8 / +4 9 200 lines/s, 37 % shed, the loop busy 4.4 of 6 cycles per byte;
             * -4 / +16 11 400 lines/s, 21 % shed, 4.9 cycles per byte, no lost input or relock (q 3.5 -> 6.5: the
             * USB budget is shared by more lines); px 96 unchanged (14 400).  Higher thresholds lost input. */
            const uint32_t lag = pc_rx.prod - e.cons; int f = s->sfrac;
            const int32_t l256 = (int32_t)(((uint64_t)lag * 256) / PE_BLK);
            lag_ema += (l256 - lag_ema) / 8;
            vfm_lagh[l256 >= 7 * 128 ? 7 : l256 / 128]++;
            if (l256 > 8 * 128) f -= 64;
            else if (lag_ema > 4 * 128) f -= 4;
            else if (lag_ema < 3 * 128) f += 16;
            s->sfrac = (uint16_t)(f < 0 ? 0 : f > 256 ? 256 : f);
            if (s->sfrac < vfm_fmin) vfm_fmin = s->sfrac;
        }
        const uint32_t c_fr = esp_cpu_get_cycle_count();
        if (++fb >= PFR || fnl + 6 > maxl) {
            if (fnl || ++idle >= 12) {        /* idle frames (nlines 0) keep the host informed while unlocked */
                unsigned bytes = fbytes;
                const uint32_t crc = s->z ? vfz_sum(out, bytes) : crcf(0, out, bytes);   /* VFZ: word sum, VFL: CRC-32 */
                const int hl = vfm_hdr(h, s->z, seq, ft_us, fnl, s->px, pend_gap, crc, vf_khz(s, s->tip16), vf_khz(s, s->blank16), vf_state(s), bytes);
                if (!ring_frame(h, hl, out, bytes)) overruns++;
                vfm_usb_adapt(s);
                seq++; pend_gap = 0; idle = 0;
            }
            if (vc && vc->n) {                /* colour records of the same blocks (VFMCOLOR) */
                unsigned cb = vc->n * crec;
                uint32_t crc = crcf(0, cout, cb);
                /* same layout as VFL where it matters: payload = n * (8 + f[4]) bytes, CRC in field 6, one seq for both */
                const int hl = vfc_hdr(h, seq, ft_us, vc->n, crec - 8, vc->every, crc, vc->step);
                if (!ring_frame(h, hl, cout, cb)) overruns++;
                seq++; vc->n = 0;
            }
            fnl = 0; fb = 0; fbytes = 0;
        }
        uint32_t wc = esp_cpu_get_cycle_count() - c1;
        vfm_tadd(1, esp_cpu_get_cycle_count() - c_fr);
        if (cauto) {   /* colour line governor: colour gets only the CPU the luma leaves.  Fewer colour lines after 4 blocks
                        * in which the CPU governor shed luma lines (sfrac < 256), at once on a backlog above 5 blocks or
                        * dropped colour records; more after 16 blocks without luma shedding and a backlog EMA (1/16)
                        * below 1.25 blocks (the luma governor sheds above 2).  (It followed the backlog alone, up to 3
                        * blocks: the luma governor shed first, live at px 128 75 % of the luma lines for colour on every
                        * 13th line.) */
            uint32_t lag = pc_rx.prod - e.cons, dr = vc->drop_rate + vc->drop_full;
            w_ema += ((int32_t)lag - w_ema) / 16;
            if (s->sfrac < c_fmin) c_fmin = s->sfrac;
            quiet++;
            if (lag > 5 * PE_BLK || dr != c_drop_seen || (c_fmin < 256 && quiet >= 4)) {
                if (vc->every < VC_EVERY_MAX) vc->every = vc_next_every(vc->every, 1);
                quiet = 0; c_fmin = 256;
            } else if (quiet >= 16) {
                if (w_ema < (int32_t)(PE_BLK * 5 / 4) && vc->every > VC_EVERY_MIN) vc->every = vc_next_every(vc->every, -1);
                quiet = 0; c_fmin = 256;
            }
            c_drop_seen = dr;
        }
        e.work_cyc += wc;
        char l[48]; if (burst_serial_poll_run_line(l, sizeof(l))) break;
        if (st_tail != last_tail || !ring_used()) { last_tail = st_tail; last_progress = esp_timer_get_time(); }
        if (esp_timer_get_time() - last_progress > 2000000) { why = "stalled"; break; }
        c_end = (uint32_t)(pc_rx.prod - e.cons) >= PE_BLK ? esp_cpu_get_cycle_count() : 0;   /* outside time only when no wait is due */
    }
#if defined(C5_VFM_BS)
    if (bsm && vbs_prio_ch >= 0) ahb_dma_ll_rx_set_priority(&AHB_DMA, (uint32_t)vbs_prio_ch, 0);
#endif
    pe_stop(&e);
#if defined(C5_VFM_BS)
    if (bsm) vbs_close(&vb);
    s->bsd = NULL;
#endif
    ring_close();
    vf_last = *s; vf_have = true;
    if (vc) { vc_last = *vc; vc_last.out = NULL; vc_last.wt = NULL; vc_have = true; vf_last.vc = &vc_last; s->vc = NULL; }
    snprintf(h, sizeof(h), "END VFM %" PRIu32 " %" PRIu32 " %" PRIu64 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %s\n", seq, e.blocks, e.lost, overruns,
             s->lines, s->l_out, s->l_drop_rate, why);
    burst_serial_drain_stop();
    reply(h);
    free(tab); free(bins); free(runs); free(out); free(cout); free(zscr); free(spfx);
    return true;
}

/* VCDATA [<VFM args after the rate index>]: bit-exact check of VFM + colour on real data.  One PARLIO snapshot of
 * 57344 bytes (current PLSB window, DC calibration as PDC), then vf_block_p8 with colour on it as one block (fresh
 * state, no rate limit, colour on the lines the arguments select; host: demod_host vfmp with 57344-byte blocks).  Replies
 *   PDATA n crc t0_us lsb nodes  + n bytes
 *   VCX nl px crc_luma nc nseg crc_col every step  + nl x (VF_REC + px) + nc x (VC_REC + 2 nseg) bytes */
static void vc_data(const char *args) {
    static vf_t vs;
    if (!vf_parse(args, &vs) || !vc_cfg.nseg || !vc_cfg.every) { reply("ERR vcdata_args\n"); return; }
    vs.fin = 20000000; vs.src = 1; vs.rate_Bps = 0;
    if (!vf_init(&vs) || !vc_init(&vc_cfg)) { reply("ERR vcdata_args\n"); return; }
    const unsigned n = 7 * PE_BLK, maxl = 30, rec = VF_REC + vs.px, crec = VC_REC + 2 * vc_cfg.nseg;   /* one block of 57344 bytes (acquisition needs > 1 line) */
    uint8_t *tab = dm_fast_alloc(256), *out = dm_fast_alloc(maxl * rec), *cout = dm_fast_alloc(maxl * crec + 4 * VC_WT);
    int16_t *bins = dm_fast_alloc((VFP_KEEP + n / 8 + 4) * sizeof(int16_t));
    vf_run_t *runs = heap_caps_malloc(384 * sizeof(vf_run_t), MALLOC_CAP_8BIT);
    uint8_t *buf = pc_use_bank1() ? PC_BANK1 : NULL;
    if (!tab || !out || !cout || !bins || !runs || !buf) { free(tab); free(out); free(cout); free(bins); free(runs); reply("ERR vcdata_memory\n"); return; }
    memcpy(tab, vf_ptab, 256);
    vs.tab = tab; vs.bins = bins; vs.runs = runs; vs.maxruns = 384;
    vs.spfx = heap_caps_malloc(VF_SPFX * 4, MALLOC_CAP_8BIT); vs.spfxn = vs.spfx ? VF_SPFX : 0;
    vc_cfg.out = cout; vc_cfg.max = maxl; vc_cfg.n = 0; vc_cfg.rate = 0; vc_cfg.wt = (int16_t *)(cout + maxl * crec); vs.vc = &vc_cfg;
    if (pc_dccal) dc_calibrate();
    int64_t t0 = 0;
    esp_err_t err = pc_snap(buf, n, pc_map, 0, &t0);
    if (err) { char m[48]; snprintf(m, sizeof(m), "ERR vcdata %d\n", (int)err); reply(m); free(tab); free(out); free(cout); free(bins); free(runs); free(vs.spfx); vs.spfx = NULL; return; }
    unsigned nl = vf_block_p8(&vs, buf, n, 0, t0 * 16, out, maxl);
    char h[160];
    snprintf(h, sizeof(h), "PDATA %u %08" PRIx32 " %" PRId64 " %d %" PRIu32 "\n", n, esp_rom_crc32_le(0, buf, n), t0, pc_lsb, pc_rx.nodes);
    bool ok = send_bytes(h, strlen(h)) && send_bytes(buf, n);
    snprintf(h, sizeof(h), "VCX %u %u %08" PRIx32 " %u %u %08" PRIx32 " %u %u\n", nl, vs.px, esp_rom_crc32_le(0, out, nl * rec), vc_cfg.n, vc_cfg.nseg,
             esp_rom_crc32_le(0, cout, vc_cfg.n * crec), vc_cfg.every, vc_cfg.step);
    if (ok) (void)(send_bytes(h, strlen(h)) && send_bytes(out, nl * rec) && send_bytes(cout, vc_cfg.n * crec));
    vf_last = vs; vf_have = true; vc_last = vc_cfg; vc_last.out = NULL; vc_last.wt = NULL; vc_have = true; vf_last.vc = &vc_last;
    free(tab); free(out); free(cout); free(bins); free(runs); free(vs.spfx); vs.spfx = NULL;
}

/* STRSRC 1: R1 * R2 = 2.5e6 / out (R2 2, 4, 8 or 5; R1 2..128: the CIC sees 2.5 MS/s) -> e.g. 250k, 125k, 100k, 50k,
 * 25k, 20k, 10k; not 200k / 500k (no integer split). */
static unsigned st_src;
static bool stream_plan_p8(unsigned out, unsigned *R1, unsigned *R2) {
    static const unsigned r2s[4] = {2, 4, 8, 5};
    for (unsigned j = 0; j < 4; j++) {
        unsigned r2 = r2s[j];
        if (2500000u % (out * r2) == 0) { unsigned r1 = 2500000u / (out * r2); if (r1 >= 2 && r1 <= 128) { *R1 = r1; *R2 = r2; return true; } }
    }
    return false;
}

/* ------------------------------------------------------------ commands */
/* Runs before demod_command / cont_command: with VFMSRC 1 (default) VFM runs on the PARLIO ring, with STRSRC 1
 * (and no explicit hardware rate) STREAM8/16 does; everything else falls through to the dump-engine handlers. */
static bool parlio_command(char *line) {
    unsigned n, rate, bits = 0; char extra; int32_t off = 0; int m;
    if (line[0] == 'P' && pc_command(line)) return true;
#if defined(C5_BS_PROBE)
    if (sscanf(line, "VFMSRC %u %c", &n, &extra) == 1 && n <= 3) { vfm_src = n; reply("OK\n"); return true; }
    if (sscanf(line, "VBSK %d %c", (int *)&n, &extra) == 1 && (int)n >= -8 && (int)n <= 8) { vbs_k = (int)n; reply("OK\n"); return true; }
    if (sscanf(line, "VBSPRIO %u %c", &n, &extra) == 1 && n <= GDMA_LL_CHANNEL_MAX_PRIORITY) { vbs_prio = n; reply("OK\n"); return true; }
    if (!strcmp(line, "VBSPRIO?")) { char h[48]; snprintf(h, sizeof(h), "VBSPRIO %u ch %d\n", vbs_prio, vbs_prio_ch); reply(h); return true; }
    if (!strcmp(line, "VBSK?")) { char h[48]; snprintf(h, sizeof(h), "VBSK %d %.2f %.2f MHz\n", vbs_k, (vbs_k - 16) * 0.3125, (vbs_k + 15) * 0.3125); reply(h); return true; }
    if (!strcmp(line, "VBSTAT?")) {   /* last VFMSRC 2 run: BitScrambler blocks, errors, short outputs, late blocks, wait and CPU per block */
        char h[320]; const vbs_t *v = &vbs_last;
        if (!vbs_have) { reply("VBSTAT none\n"); return true; }
        snprintf(h, sizeof(h), "VBSTAT blocks %" PRIu32 " errs %" PRIu32 " short %" PRIu32 " late %" PRIu32 " wait_us %.1f cpu_cpb %.3f chk %" PRIu32 " bad %" PRIu32 " first %" PRIu32 " nbad %" PRIu32 " slot %" PRIu32 "\n",
                 v->n, v->errs, v->short_out, v->late, v->n ? (double)v->wait_us / v->n : 0.0, v->n ? (double)v->cpu_cyc / ((double)v->n * PE_BLK) : 0.0,
                 v->chk, v->chk_bad, v->chk_first & 0xffffu, (v->chk_first >> 16) & 0x7fffu, v->chk_first >> 31);
        reply(h);
        for (unsigned i = 0; i < 3; i++) {
            static const char *const nm[3] = {"block", "frame", "outside"};
            snprintf(h, sizeof(h), "VFMCYC %s quarter_blocks %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 " | %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 "+ max_blocks %.2f\n", nm[i],
                     vfm_th[i][0], vfm_th[i][1], vfm_th[i][2], vfm_th[i][3], vfm_th[i][4], vfm_th[i][5], vfm_th[i][6], vfm_th[i][7], vfm_tmax[i] / (double)(PE_BLK * 6));
            reply(h);
        }
        snprintf(h, sizeof(h), "VFMLAG half_blocks %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 "+ fmin %u\n",
                 vfm_lagh[0], vfm_lagh[1], vfm_lagh[2], vfm_lagh[3], vfm_lagh[4], vfm_lagh[5], vfm_lagh[6], vfm_lagh[7], (unsigned)vfm_fmin);
        reply(h);
        /* shadow: bins compared, |diff| > 128 (2*pi), 16 < |diff| <= 128, mean diff in kHz (1 unit per 0.2 us = 19.53 kHz) */
        snprintf(h, sizeof(h), "VBSHADOW blocks %" PRIu32 " bins %" PRIu32 " wrap %" PRIu32 " big %" PRIu32 " bias_khz %.1f\n", v->sh_n, v->sh_bins, v->sh_wrap, v->sh_big,
                 v->sh_bins ? (double)v->sh_sum / v->sh_bins * 19.53125 : 0.0);
        reply(h); return true;
    }
#elif defined(C5_VFM_BS)
    if (sscanf(line, "VFMSRC %u %c", &n, &extra) == 1 && n <= 2) { vfm_src = n; reply("OK\n"); return true; }
#else
    if (sscanf(line, "VFMSRC %u %c", &n, &extra) == 1 && n <= 1) { vfm_src = n; reply("OK\n"); return true; }
#endif
    if (sscanf(line, "VFMZ %u %c", &n, &extra) == 1 && n <= 1) { vfz_mode = n; reply("OK\n"); return true; }
    if (!strcmp(line, "VFMZ?")) {   /* mode | last run: compressed lines, bytes per record, mean q, retries */
        char h[128]; const vf_t *v = &vf_last;
        if (vf_have && v->z_lines) snprintf(h, sizeof(h), "VFMZ %u lines %" PRIu32 " bytes_per_line %.1f q_mean %.2f retry %" PRIu32 " table_clears %" PRIu32 "\n", vfz_mode, v->z_lines,
                                            (double)v->z_bytes / v->z_lines, (double)v->z_qsum / v->z_lines, v->z_retry, v->z_tclr);
        else snprintf(h, sizeof(h), "VFMZ %u\n", vfz_mode);
        reply(h); return true;
    }
    if (sscanf(line, "STRSRC %u %c", &n, &extra) == 1 && n <= 1) { st_src = n; reply("OK\n"); return true; }
    if (!strcmp(line, "STRSRC?")) { reply(st_src ? "STRSRC 1 PARLIO\n" : "STRSRC 0 DUMP\n"); return true; }
    if (!strcmp(line, "VFMSRC?")) { reply(vfm_src == 3 ? "VFMSRC 3 PARLIO+BITSCRAMBLER pipeline, CPU discriminator\n" : vfm_src == 2 ? "VFMSRC 2 PARLIO+BITSCRAMBLER\n" : vfm_src ? "VFMSRC 1 PARLIO\n" : "VFMSRC 0 DUMP\n"); return true; }
    if (!strncmp(line, "VCDATA", 6) && (line[6] == ' ' || !line[6])) { vc_data(line + 6); return true; }
    if (vfm_src && !strncmp(line, "VFM ", 4)) {
        unsigned div; int nn = 0; static vf_t vs;
        if (sscanf(line + 4, "%u%n", &div, &nn) != 1 || (div != 2 && div != 3) || !vf_parse(line + 4 + nn, &vs)) { reply("ERR vfm_args\n"); return true; }
        vfm_run_p8(&vs);
        return true;
    }
    uint32_t lim32 = 0; unsigned dcb = 1, hwi = 99;
    if (st_src && (((m = sscanf(line, "STREAM8 %u %" SCNd32 " %" SCNu32 " %u %u %c", &rate, &off, &lim32, &dcb, &hwi, &extra)) >= 1 && m <= 5 && (bits = 8)) ||
                   ((m = sscanf(line, "STREAM16 %u %" SCNd32 " %" SCNu32 " %u %u %c", &rate, &off, &lim32, &dcb, &hwi, &extra)) >= 1 && m <= 5 && (bits = 16)))) {
        if (hwi != 99) return false;             /* explicit hardware rate: dump engine (cont_command) */
        if (m < 2) off = 0;
        if (m < 3) lim32 = 0;
        if (m < 4) dcb = 1;
        unsigned R1, R2;   /* gap-free PARLIO source, 2.5 MS/s after the boxcar-16 */
        bool ok = rate >= 1000 && rate <= 500000 && stream_plan_p8(rate, &R1, &R2) && off <= (int32_t)(2500000 / R1 / 4) && off >= -(int32_t)(2500000 / R1 / 4);
        if (!ok) { reply("ERR stream_args\n"); return true; }
        stream_run_p8(bits, R1, R2, off, lim32, dcb != 0);
        return true;
    }
    if (!strcmp(line, "PBENCH")) {   /* diagnostic: vf_disc_p8 cycles per byte, data in bank 1 (live GDMA ring or idle) vs heap */
        uint8_t *hb = heap_caps_malloc(PE_BLK, MALLOC_CAP_DMA | MALLOC_CAP_8BIT); int16_t *vb = heap_caps_malloc((PE_BLK / 8 + 4) * 2, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
        uint8_t *tb = heap_caps_malloc(256, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
        if (!hb || !vb || !tb) { free(hb); free(vb); free(tb); reply("ERR pbench_memory\n"); return true; }
        memcpy(tb, vf_ptab, 256); memcpy(hb, PC_BANK1, PE_BLK);
        unsigned pp = 0; uint32_t c0, cyc[3] = {0, 0, 0};
        c0 = esp_cpu_get_cycle_count(); vf_disc_p8(PC_BANK1, PE_BLK / 8, tb, &pp, vb); cyc[0] = esp_cpu_get_cycle_count() - c0;
        c0 = esp_cpu_get_cycle_count(); vf_disc_p8(hb, PE_BLK / 8, tb, &pp, vb); cyc[1] = esp_cpu_get_cycle_count() - c0;
        static pe_t be; uint32_t live = 0;
        if (!pe_start(&be)) {   /* while the GDMA writes the ring */
            uint32_t g; int64_t t; const uint8_t *x = pe_next(&be, &g, &t);
            if (x) { c0 = esp_cpu_get_cycle_count(); vf_disc_p8(x, PE_BLK / 8, tb, &pp, vb); live = esp_cpu_get_cycle_count() - c0;
                     c0 = esp_cpu_get_cycle_count(); vf_disc_p8(hb, PE_BLK / 8, tb, &pp, vb); cyc[2] = esp_cpu_get_cycle_count() - c0; }
            pe_stop(&be);
        }
        char h[160]; snprintf(h, sizeof(h), "PBENCH bank1_idle %.2f heap %.2f bank1_live %.2f heap_live %.2f cyc/byte\n", cyc[0] / (double)PE_BLK, cyc[1] / (double)PE_BLK,
                              live / (double)PE_BLK, cyc[2] / (double)PE_BLK);
        reply(h); free(hb); free(vb); free(tb); return true;
    }
    return false;
}
