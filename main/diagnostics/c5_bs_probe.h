/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 ESPsoup contributors
 *
 * ESP32-C5 BitScrambler feasibility probe (-DC5_BS_PROBE=ON builds only; never packaged).
 *
 * Question: can the BitScrambler (loopback mode: GDMA TX -> BitScrambler -> GDMA RX) take every byte of the
 * 40 MB/s PARLIO ring through a table-driven program while PARLIO keeps writing the ring, and how much CPU is left?
 *
 *   BSBENCH [<runs> [<burst>]]   memory -> memory: copy 8 KB, copy 2 KB (call overhead), lut2 8 KB; MB/s and check
 *       BSB <prog> <bytes> burst <b> <MB/s> <us/call> <bytes_out> <checked> <bad> <first_bad> <lut_order>
 *   BSLIVE <prog> <sec> [<load> [<burst>]]  PARLIO ring (as VFM) and every 8 KB block through the BitScrambler
 *       END BSLIVE blocks lost overruns late duty bs_MBps call_us_avg call_us_max spin_frac load_frac checked bad
 *
 * prog 0 = bs_copy (4 bytes per cycle), 1 = bs_lut2 (two dependent LUT lookups per byte, the cost structure of a
 * table-driven phase tracker such as the C5VRX demodulator; the table itself is synthetic, see bs_lut2.bsasm).
 * load 1 = a priority-0 task sums the BitScrambler output while the main task waits for the DMA: its byte rate
 * against an idle baseline is the CPU share left for real work (spin_frac = time the main task only waited for
 * the next PARLIO block, also free in a real design).
 */
#pragma once
#include "driver/bitscrambler.h"
#include "driver/bitscrambler_loopback.h"
#include "hal/bitscrambler_peri_select.h"
#include "esp_private/gdma.h"

BITSCRAMBLER_PROGRAM(bsb_prog_copy, "bs_copy");
BITSCRAMBLER_PROGRAM(bsb_prog_lut2, "bs_lut2");
BITSCRAMBLER_PROGRAM(bsb_prog_lutid, "bs_lutid");
BITSCRAMBLER_PROGRAM(bsb_prog_lutid8, "bs_lutid8");

#define BSB_OUT (PE_BLK + 64u)

/* Synthetic tables of bs_lut2: states 0..47, token = f(byte). */
static void bsb_make_lut(uint16_t *l) {
    memset(l, 0, 1024 * sizeof(uint16_t));
    for (unsigned s = 0; s < 48; s++)
        for (unsigned t = 0; t < 16; t++) l[s * 16 + t] = (uint16_t)(((s + 3 * t) & 63u) | (((s * 5 + t) % 48u) << 6));
    for (unsigned b = 0; b < 256; b++) l[768 + b] = (uint16_t)(((b * 7u) ^ (b >> 3)) & 15u);
}
/* LUT entry i; swap = the other half-word order of the 32-bit LUT words */
static inline unsigned bsb_l(const uint16_t *l, unsigned i, bool swap) { return l[swap ? i ^ 1u : i]; }
/* Expected out[k + 1] from in[k] for a start state; returns mismatches over n bytes (first one in *first). */
static unsigned bsb_model(const uint8_t *in, unsigned n, const uint8_t *out, unsigned nout, const uint16_t *l, bool swap,
                          unsigned state, unsigned *first) {
    unsigned bad = 0; *first = 0xffffffffu;
    for (unsigned k = 0; k < n && k + 1 < nout; k++) {
        unsigned e = bsb_l(l, state * 16 + (bsb_l(l, 768 + in[k], swap) & 15u), swap);
        state = (e >> 6) & 63u;
        if (out[k + 1] != (e & 63u)) { if (!bad) *first = k + 1; bad++; }
    }
    return bad;
}
/* Check a bs_lut2 output: the start state (from the reset value of the output register) and the half-word order
 * are not documented -> try all, report the best. */
static unsigned bsb_check_lut2(const uint8_t *in, unsigned n, const uint8_t *out, unsigned nout, const uint16_t *l,
                               unsigned *first, int *order) {
    unsigned best = 0xffffffffu, bf = 0; int bo = -1;
    for (int sw = 0; sw < 2; sw++)
        for (unsigned s = 0; s < 64; s++) {
            unsigned f, b = bsb_model(in, n < 64 ? n : 64, out, nout, l, sw, s, &f);
            if (b < best) { best = b; bo = sw * 100 + (int)s; }
        }
    best = bsb_model(in, n, out, nout, l, bo >= 100, (unsigned)(bo % 100), &bf);
    *first = bf; *order = bo;
    return best;
}
static void bsb_fill(uint8_t *p, unsigned n, uint32_t seed) {
    for (unsigned j = 0; j < n; j++) { seed = seed * 1664525u + 1013904223u; p[j] = (uint8_t)(seed >> 24); }
}

/* The loopback driver leaves the GDMA data burst off.  Its channel handles are private: mirror the start of
 * bitscrambler_loopback_t (esp_driver_bitscrambler/src, this ESP-IDF revision) to set the burst size (probe only). */
typedef struct {
    struct { bitscrambler_config_t cfg; void *hw; void *clean_up; void *ctx; bool loopback; } bs;
    gdma_channel_handle_t tx_channel, rx_channel;
} bsb_loopback_mirror_t;
static unsigned bsb_burst;        /* 0 = driver default (no data burst), else 4..64 */
static esp_err_t bsb_open(bitscrambler_handle_t *bs, unsigned prog, uint16_t *lut) {
    esp_err_t e = bitscrambler_loopback_create(bs, SOC_BITSCRAMBLER_ATTACH_GPSPI2, BSB_OUT);
    if (e) return e;
    if (bsb_burst) {
        bsb_loopback_mirror_t *m = (bsb_loopback_mirror_t *)*bs;
        gdma_transfer_config_t tc = { .max_data_burst_size = bsb_burst };
        e = gdma_config_transfer(m->tx_channel, &tc);
        if (!e) e = gdma_config_transfer(m->rx_channel, &tc);
        if (e) { bitscrambler_free(*bs); *bs = NULL; return e; }
    }
    static const uint8_t *const progs[] = { bsb_prog_copy, bsb_prog_lut2, bsb_prog_lutid, bsb_prog_lutid8 };
    e = bitscrambler_load_program(*bs, progs[prog]);
    if (!e && prog) e = bitscrambler_load_lut(*bs, lut, 2048);
    if (e) { bitscrambler_free(*bs); *bs = NULL; }
    return e;
}

/* ------------------------------------------------- memory -> memory */
static void bsb_bench(unsigned runs) {
    uint8_t *in = heap_caps_aligned_alloc(64, PE_BLK, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    uint8_t *out = heap_caps_aligned_alloc(64, BSB_OUT, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    uint16_t *lut = heap_caps_malloc(1024 * sizeof(uint16_t), MALLOC_CAP_8BIT);
    if (!in || !out || !lut) { free(in); free(out); free(lut); reply("ERR bsbench_memory\n"); return; }
    bsb_fill(in, PE_BLK, 12345); bsb_make_lut(lut);
    char h[200];
    for (unsigned pv = 0; pv < 3; pv++) {
        unsigned prog = pv == 2, nb = pv == 1 ? 2048u : PE_BLK;
        bitscrambler_handle_t bs; esp_err_t e = bsb_open(&bs, prog, lut);
        if (e) { snprintf(h, sizeof(h), "ERR bsbench_open %u %d\n", prog, (int)e); reply(h); continue; }
        size_t w = 0; memset(out, 0xee, BSB_OUT);
        e = bitscrambler_loopback_run(bs, in, nb, out, BSB_OUT, &w);               /* warm-up + check */
        unsigned bad = 0, first = 0xffffffffu, checked; int order = -1;
        if (prog == 0) { checked = w < nb ? w : nb; for (unsigned k = 0; k < checked; k++) if (out[k] != in[k]) { if (!bad) first = k; bad++; } }
        else { checked = (w < PE_BLK + 1 ? w : PE_BLK + 1) - 1; bad = bsb_check_lut2(in, PE_BLK, out, w, lut, &first, &order); }
        int64_t t0 = esp_timer_get_time(); size_t w2 = 0;
        for (unsigned r = 0; r < runs && !e; r++) e = bitscrambler_loopback_run(bs, in, nb, out, BSB_OUT, &w2);
        int64_t dt = esp_timer_get_time() - t0;
        bitscrambler_free(bs);
        if (e) { snprintf(h, sizeof(h), "ERR bsbench_run %u %d\n", prog, (int)e); reply(h); continue; }
        snprintf(h, sizeof(h), "BSB %s %u burst %u %.2f %.1f %u %u %u %d %d\n", prog ? "lut2" : "copy", nb, bsb_burst, dt > 0 ? (double)nb * runs / dt : 0.0,
                 (double)dt / runs, (unsigned)w, checked, bad, first == 0xffffffffu ? -1 : (int)first, order);
        reply(h);
    }
    free(in); free(out); free(lut);
}

/* ------------------------------------------------- live on the PARLIO ring */
static volatile bool bsb_load_on, bsb_load_done;
static volatile uint32_t bsb_load_bytes;
static uint32_t bsb_load_sink;
static void bsb_load_task(void *arg) {
    const volatile uint32_t *p = (const volatile uint32_t *)arg; uint32_t x = 0;
    while (bsb_load_on) {
        for (unsigned j = 0; j < PE_BLK / 4; j++) x += p[j];
        bsb_load_bytes += PE_BLK;
    }
    bsb_load_sink = x; bsb_load_done = true;
    vTaskDelete(NULL);
}
static bool bsb_load_start(uint8_t *buf) {
    bsb_load_on = true; bsb_load_done = false; bsb_load_bytes = 0;
    return xTaskCreate(bsb_load_task, "bsload", 2048, buf, 0, NULL) == pdPASS;
}
static void bsb_load_stop(void) {
    bsb_load_on = false;
    for (unsigned j = 0; j < 100 && !bsb_load_done; j++) vTaskDelay(1);
}

static void bsb_live(unsigned prog, unsigned seconds, unsigned load) {
    uint8_t *out = heap_caps_aligned_alloc(64, BSB_OUT, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    uint8_t *chk = heap_caps_malloc(PE_BLK, MALLOC_CAP_8BIT);
    uint16_t *lut = heap_caps_malloc(1024 * sizeof(uint16_t), MALLOC_CAP_8BIT);
    if (!out || !chk || !lut) { free(out); free(chk); free(lut); reply("ERR bslive_memory\n"); return; }
    bsb_make_lut(lut);
    char h[260];
    double base = 0;                                   /* load task bytes/s with the CPU otherwise idle */
    if (load) {
        memset(out, 1, BSB_OUT);
        if (!bsb_load_start(out)) { free(out); free(chk); free(lut); reply("ERR bslive_task\n"); return; }
        int64_t t0 = esp_timer_get_time(); vTaskDelay(pdMS_TO_TICKS(500)); uint32_t b = bsb_load_bytes;
        base = b / ((esp_timer_get_time() - t0) * 1e-6);
        bsb_load_stop();
    }
    bitscrambler_handle_t bs; esp_err_t err = bsb_open(&bs, prog, lut);
    if (err) { snprintf(h, sizeof(h), "ERR bslive_open %d\n", (int)err); reply(h); free(out); free(chk); free(lut); return; }
    static pe_t pe;
    pc_level_robust = true; err = pe_start(&pe); pc_level_robust = false;
    if (err) { bitscrambler_free(bs); free(out); free(chk); free(lut); snprintf(h, sizeof(h), "ERR bslive_parlio %d\n", (int)err); reply(h); return; }
    snprintf(h, sizeof(h), "OK BSLIVE %s %u %u burst %u lsb %u\n", prog ? "lut2" : "copy", seconds, load, bsb_burst, pe.lsb);
    reply(h);
    if (load) bsb_load_start(out);
    uint64_t call_us = 0, spin_us = 0, bs_bytes = 0; uint32_t call_max = 0, calls = 0, errs = 0, checked = 0, bad = 0;
    const char *why = "time";
    int64_t t_beg = esp_timer_get_time(), t_end = t_beg + (int64_t)seconds * 1000000; uint32_t lb0 = bsb_load_bytes;
    while (esp_timer_get_time() < t_end) {
        uint32_t gap; int64_t t16;
        int64_t a = esp_timer_get_time();
        const uint8_t *x = pe_next(&pe, &gap, &t16);
        int64_t b = esp_timer_get_time(); spin_us += b - a;
        if (!x) { why = "capture_error"; break; }
        bool do_chk = prog && (calls & 1023u) == 512u;     /* every 1024th block: keep the input, check after the call */
        if (do_chk) memcpy(chk, x, PE_BLK);
        size_t w = 0;
        int64_t c = esp_timer_get_time();
        if (bitscrambler_loopback_run(bs, (void *)x, PE_BLK, out, BSB_OUT, &w)) errs++;
        int64_t d = esp_timer_get_time();
        pe_done(&pe);
        uint32_t cu = (uint32_t)(d - c); call_us += cu; if (cu > call_max) call_max = cu; calls++; bs_bytes += PE_BLK;
        if (do_chk) {                                    /* input copied before the call; the ring may move on meanwhile */
            unsigned f; int o; bad += bsb_check_lut2(chk, PE_BLK, out, w, lut, &f, &o) ? 1 : 0; checked++;
        }
        if (pc_poll_stop()) { why = "stop"; break; }
    }
    int64_t wall = esp_timer_get_time() - t_beg; uint32_t lbytes = bsb_load_bytes - lb0;
    if (load) bsb_load_stop();
    pe_stop(&pe);
    bitscrambler_free(bs);
    const pe_t *e = &pe_last; double tot = (double)e->cons64;
    double lf = load && base > 0 ? (lbytes / (wall * 1e-6)) / base : -1.0;
    snprintf(h, sizeof(h), "END BSLIVE %" PRIu32 " %" PRIu64 " %" PRIu32 " %" PRIu32 " %.4f %.2f %.1f %" PRIu32 " %.3f %.3f %" PRIu32 " %" PRIu32 " errs %" PRIu32 " %s\n",
             e->blocks, e->lost, e->overruns, e->late, tot > 0 ? 1.0 - (double)e->lost / tot : 0.0, wall > 0 ? (double)bs_bytes / wall : 0.0,
             calls ? (double)call_us / calls : 0.0, call_max, wall > 0 ? (double)spin_us / wall : 0.0, lf, checked, bad, errs, why);
    burst_serial_drain_stop();
    reply(h);
    free(out); free(chk); free(lut);
}

/* BSDISC: bit-exact check of bs_vfdisc on real data.  One PARLIO snapshot of 7 x 8 KB (window as PLSB / AUTO, DC
 * calibration as PDC), every block through the BitScrambler; the steps are compared with the CPU model, and the bins
 * (vf_disc_bs) with the 8-bit CPU discriminator vf_disc_p8 on the same bytes (quantisation 5 vs 8 bit phase).
 *   BSDISC [<k>]  blocks words_min mismatches first_bad | bins n rms_cpu rms_diff max_diff wraps | lsb k | cyc/byte p8 bs
 * wraps = bins that differ from the CPU by more than half a cycle (a phase step wrapped on one side only). */
static void bsb_disc(int k) {
    static vbs_t v; char h[220];
    int ksave = vbs_k; vbs_k = k; esp_err_t e = vbs_open(&v); vbs_k = ksave;
    int16_t *va = heap_caps_malloc((PE_BLK / 8) * 2, MALLOC_CAP_8BIT), *vb2 = heap_caps_malloc((PE_BLK / 8) * 2, MALLOC_CAP_8BIT);
    if (e || !va || !vb2) { if (!e) vbs_close(&v); free(va); free(vb2); snprintf(h, sizeof(h), "ERR bsdisc %d\n", (int)e); reply(h); return; }
    const unsigned nblk = 7, n = nblk * PE_BLK; uint8_t *buf = PC_BANK1;
    if (pc_dccal) dc_calibrate();
    unsigned pk = 0, lsb; if (pc_lsb >= 0) lsb = (unsigned)pc_lsb; else { pc_level_robust = true; lsb = pc_level(&pk); pc_level_robust = false; }
    uint8_t m[8]; pc_map_window(m, lsb);
    e = pc_snap(buf, n, m, 0, NULL);
    if (e) { vbs_close(&v); free(va); free(vb2); snprintf(h, sizeof(h), "ERR bsdisc_snap %d\n", (int)e); reply(h); return; }
    unsigned bad = 0, first = 0xffffffffu, wmin = 0xffffffffu, pa = 0, pb = 0, maxd = 0, wraps = 0; double s_cpu = 0, s_diff = 0; unsigned nbins = 0; uint64_t cyc_p8 = 0, cyc_bs = 0;
    for (unsigned j = 0; j < nblk; j++) {
        const uint8_t *x = buf + j * PE_BLK; size_t w = 0;
        if (bsl_start(v.h, x, PE_BLK, v.d[0], VBS_OUT) || !bsl_wait(v.h, &w, pdMS_TO_TICKS(5))) { bad++; continue; }
        if (w < wmin) wmin = w;
        const int8_t *d = (const int8_t *)v.d[0];
        unsigned qp = 0;                                   /* the program starts with p_prev = 0 */
        for (unsigned g = 0; g < PE_BLK / 4 && g + 1 < w; g++) {
            unsigned q = vf_q5(vf_ptab[x[4 * g + 3]]);
            int ex = vf_step5(q, qp, k); qp = q;
            if (d[g + 1] != ex) { if (first == 0xffffffffu) first = j * (PE_BLK / 4) + g; bad++; }
        }
        if (!j) { pa = vf_ptab[x[3]]; pb = vf_q5(pa); }
        uint32_t c0 = esp_cpu_get_cycle_count();
        vf_disc_p8(x, PE_BLK / 8, vf_ptab, &pa, va);
        uint32_t c1 = esp_cpu_get_cycle_count();
        vf_disc_bs(x, d + 1, PE_BLK / 8, vf_ptab, &pb, k, vb2);
        cyc_p8 += c1 - c0; cyc_bs += esp_cpu_get_cycle_count() - c1;
        for (unsigned b = 0; b < PE_BLK / 8; b++) {
            int df = va[b] - vb2[b]; unsigned ad = df < 0 ? -df : df;
            if (ad > maxd) maxd = ad;
            if (ad > 128) wraps++;
            s_cpu += (double)va[b] * va[b]; s_diff += (double)df * df; nbins++;
        }
    }
    vbs_close(&v);
    snprintf(h, sizeof(h), "BSDISC %u %u %u %d | bins %u %.2f %.2f %u %u | lsb %u k %d | cyc/byte p8 %.2f bs %.2f\n", nblk, wmin, bad, first == 0xffffffffu ? -1 : (int)first, nbins,
             sqrt(s_cpu / nbins), sqrt(s_diff / nbins), maxd, wraps, lsb, k, (double)cyc_p8 / n, (double)cyc_bs / n);
    reply(h);
    free(va); free(vb2);
}

static bool bs_probe_command(char *line) {
    if (!strncmp(line, "BSDISC", 6) && (line[6] == ' ' || !line[6])) {
        int k = vbs_k; char x2; int m2 = sscanf(line, "BSDISC %d %c", &k, &x2);
        if (m2 > 1 || k < -8 || k > 8) { reply("ERR bsdisc_args\n"); return true; }
        bsb_disc(k); return true;
    }
    unsigned a = 0, b = 0, c = 0; char x; int m;
    if (!strncmp(line, "BSBENCH", 7) && (line[7] == ' ' || !line[7])) {
        unsigned runs = 200, burst = 0; m = sscanf(line, "BSBENCH %u %u %c", &runs, &burst, &x);
        if (m > 2 || runs < 1 || runs > 100000 || (burst & (burst - 1)) || burst > 64) { reply("ERR bsbench_args\n"); return true; }
        bsb_burst = burst;
        bsb_bench(runs); return true;
    }
    if (!strcmp(line, "BSLUT8")) {   /* 2048 x 8 LUT: which address bits?  LUT8[i] = hash(i); count matching outputs */
        uint8_t *in = heap_caps_aligned_alloc(64, 256, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
        uint8_t *out = heap_caps_aligned_alloc(64, 512, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
        uint8_t *lut = heap_caps_malloc(2048, MALLOC_CAP_8BIT);
        if (!in || !out || !lut) { free(in); free(out); free(lut); reply("ERR bslut_memory\n"); return true; }
        for (unsigned k = 0; k < 2048; k++) lut[k] = (uint8_t)((k * 73u + 11u) ^ (k >> 8) * 29u);
        for (unsigned k = 0; k < 256; k++) in[k] = (uint8_t)(k * 37 + 5);
        bsb_burst = 32; bitscrambler_handle_t bs; esp_err_t e = bsb_open(&bs, 3, (uint16_t *)lut); size_t w = 0;
        if (!e) { memset(out, 0xee, 512); e = bitscrambler_loopback_run(bs, in, 256, out, 512, &w); bitscrambler_free(bs); }
        unsigned m11 = 0, m10 = 0, mhi = 0;   /* O16..O26 -> 1280+b; O16..O25 -> 256+b; O21..O31 -> (b>>5)+40 */
        for (unsigned k = 0; k + 1 < w && k < 255; k++) {
            m11 += out[k + 1] == lut[1280 + in[k]]; m10 += out[k + 1] == lut[256 + in[k]]; mhi += out[k + 1] == lut[(in[k] >> 5) + 40];
        }
        char h[96]; snprintf(h, sizeof(h), "BSLUT8 %d %u O16_26 %u O16_25 %u O21_31 %u\n", (int)e, (unsigned)w, m11, m10, mhi); reply(h);
        free(in); free(out); free(lut); return true;
    }
    if (!strcmp(line, "BSLUT")) {   /* LUT latency / address map: in bytes and the 16-bit outputs of bs_lutid */
        uint8_t *in = heap_caps_aligned_alloc(64, 256, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
        uint8_t *out = heap_caps_aligned_alloc(64, 1024, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
        uint16_t *lut = heap_caps_malloc(2048, MALLOC_CAP_8BIT);
        if (!in || !out || !lut) { free(in); free(out); free(lut); reply("ERR bslut_memory\n"); return true; }
        for (unsigned k = 0; k < 1024; k++) lut[k] = (uint16_t)k;
        for (unsigned k = 0; k < 256; k++) in[k] = (uint8_t)(k * 37 + 5);
        bsb_burst = 32; bitscrambler_handle_t bs; esp_err_t e = bsb_open(&bs, 2, lut); size_t w = 0;
        if (!e) { memset(out, 0xee, 1024); e = bitscrambler_loopback_run(bs, in, 256, out, 1024, &w); bitscrambler_free(bs); }
        char h[400]; int o = snprintf(h, sizeof(h), "BSLUT %d %u in", (int)e, (unsigned)w);
        for (unsigned k = 0; k < 12; k++) o += snprintf(h + o, sizeof(h) - o, " %u", in[k]);
        o += snprintf(h + o, sizeof(h) - o, " out");
        for (unsigned k = 0; k < 12; k++) o += snprintf(h + o, sizeof(h) - o, " %u", (unsigned)(out[2 * k] | out[2 * k + 1] << 8));
        snprintf(h + o, sizeof(h) - o, "\n"); reply(h);
        free(in); free(out); free(lut); return true;
    }
    if (!strncmp(line, "BSLIVE ", 7)) {
        unsigned burst = 0;
        m = sscanf(line, "BSLIVE %u %u %u %u %c", &a, &b, &c, &burst, &x);
        if (m < 2 || m > 4 || a > 1 || !b || b > 600 || c > 1 || (burst & (burst - 1)) || burst > 64) { reply("ERR bslive_args\n"); return true; }
        bsb_burst = burst;
        bsb_live(a, b, m >= 3 ? c : 0); return true;
    }
    return false;
}
