/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 ESPsoup contributors
 *
 * VFZBENCH [<reps>]: the VFMZ line encoder (demod_dsp.h; the slicer's share, the |step| sum, is not timed) on 48 stored live NTSC lines (c5_vfz_lines.h), q 1, 2, 4, 8:
 *   VFZBENCH q <q> bytes_per_line <b> cyc_per_px <c> bad <n>   (bad = records that vfz_dec does not decode to the
 *   encoder's own pixels), one line per q.  Probe build (-DC5_BS_PROBE=ON) only.
 */
#pragma once
#include "c5_vfz_lines.h"

static bool vfz_bench_command(const char *line) {
    unsigned reps = 20; char x;
    if (strncmp(line, "VFZBENCH", 8) || (line[8] && line[8] != ' ')) return false;
    if (line[8] && (sscanf(line + 8, "%u %c", &reps, &x) != 1 || !reps || reps > 1000)) { reply("ERR vfzbench_args\n"); return true; }
    uint8_t *mem = heap_caps_calloc(1, 4 * 256 + 1024 + VFZ_TAB * 4, MALLOC_CAP_8BIT);   /* o, rec, dec, zbuf, scratch, tables */ vf_t *sp = heap_caps_calloc(1, sizeof(vf_t), MALLOC_CAP_8BIT);
    if (!mem || !sp) { free(mem); free(sp); reply("ERR vfzbench_memory\n"); return true; }
    uint8_t *o = mem, *rec = mem + 256, *dec = mem + 512; 
    sp->px = VFZB_PX; sp->zbuf = mem + 768; sp->zscr = mem + 768 + 256; sp->ztab = (int32_t *)(mem + 768 + 256 + 1024); memset(sp->ztag, 0xff, sizeof(sp->ztag));
    static const unsigned qs[4] = {1, 2, 4, 8};
    for (unsigned qi = 0; qi < 4; qi++) {
        uint64_t cyc = 0, bytes = 0; unsigned bad = 0;
        for (unsigned r = 0; r < reps; r++)
            for (unsigned l = 0; l < VFZB_LINES; l++) {
                memcpy(sp->zbuf, vfzb_lines[l], VFZB_PX);
                const unsigned mad = vfz_mad(sp->zbuf, VFZB_PX);   /* (live: computed by the slicer) */
                uint32_t c0 = esp_cpu_get_cycle_count();
                unsigned len = vfz_bench_enc(sp, mad, qs[qi], o);
                cyc += esp_cpu_get_cycle_count() - c0; bytes += VFZ_REC + len;
                if (!r) {   /* check once: decoder output = encoder's pixels (encode again with rec) */
                    sp->zrec = rec; unsigned len2 = vfz_bench_enc(sp, mad, qs[qi], o); sp->zrec = NULL;
                    if (len2 != len || vfz_dec(o, len, VFZB_PX, dec) || memcmp(dec, rec, VFZB_PX)) bad++;
                }
            }
        char h[120]; snprintf(h, sizeof(h), "VFZBENCH q %u bytes_per_line %.1f cyc_per_px %.1f bad %u\n", qs[qi], (double)bytes / (reps * VFZB_LINES),
                              (double)cyc / ((double)reps * VFZB_LINES * VFZB_PX), bad);
        reply(h);
    }
    {   /* per-pixel slope and per-line overhead at q 4: the same lines cut to 64 pixels */
        uint64_t cyc[2] = {0, 0};
        for (unsigned h = 0; h < 2; h++) {
            sp->px = h ? VFZB_PX : 64;
            for (unsigned r = 0; r < reps; r++)
                for (unsigned l = 0; l < VFZB_LINES; l++) {
                    memcpy(sp->zbuf, vfzb_lines[l], sp->px); sp->zbuf[sp->px] = 0;
                    const unsigned mad = vfz_mad(sp->zbuf, sp->px);
                    uint32_t c0 = esp_cpu_get_cycle_count();
                    vfz_bench_enc(sp, mad, 4, o);
                    cyc[h] += esp_cpu_get_cycle_count() - c0;
                }
        }
        const double n = (double)reps * VFZB_LINES, c64 = cyc[0] / n, c128 = cyc[1] / n, sl = (c128 - c64) / (VFZB_PX - 64);
        char h[120]; snprintf(h, sizeof(h), "VFZBENCH q 4 slope_cyc_per_px %.1f per_line_cyc %.0f\n", sl, c128 - sl * VFZB_PX); reply(h);
    }
    {   /* slicer (NTSC active line, 263 bins -> VFZB_PX pixels), plain and with the |step| sum */
        int16_t *bins = heap_caps_malloc(512 * sizeof(int16_t), MALLOC_CAP_8BIT);
        if (bins) {
            uint32_t r = 1;
            for (unsigned i = 0; i < 512; i++) { r = r * 1103515245u + 12345u; bins[i] = (int16_t)(600 + (int)((r >> 16) & 1023)); }
            int16_t *ob = sp->bins; sp->bins = bins; sp->px = VFZB_PX; sp->pol = 1; sp->tip16 = 300 << 4; sp->blank16 = 1400 << 4;
            uint32_t *spfx = heap_caps_malloc(VF_SPFX * 4, MALLOC_CAP_8BIT);
            uint64_t cyc[4] = {0, 0, 0, 0};
            for (unsigned h = 0; h < 4; h++) {
                sp->spfx = h < 2 ? NULL : spfx; sp->spfxn = sp->spfx ? VF_SPFX : 0;
                for (unsigned rr = 0; rr < reps; rr++)
                    for (unsigned l = 0; l < VFZB_LINES; l++) {
                        const int64_t a0 = ((int64_t)(20 + l) << 16) + (int64_t)l * 1361;
                        uint32_t c0 = esp_cpu_get_cycle_count();
                        if (h & 1) vf_slice_m(sp, 500, a0, VF_ACTL[2], sp->zbuf); else vf_slice(sp, 500, a0, VF_ACTL[2], sp->zbuf);
                        cyc[h] += esp_cpu_get_cycle_count() - c0;
                    }
            }
            sp->bins = ob; sp->spfx = NULL; free(bins); free(spfx);
            const double n = (double)reps * VFZB_LINES;
            char h[160]; snprintf(h, sizeof(h), "VFZBENCH slice ref cyc_per_px %.1f with_mad %.1f | fast %.1f with_mad %.1f\n", cyc[0] / n / VFZB_PX, cyc[1] / n / VFZB_PX, cyc[2] / n / VFZB_PX, cyc[3] / n / VFZB_PX);
            reply(h);
        }
    }
    {   /* core latencies: 100 dependent mul / independent mul pairs / dependent loads / dependent add+load */
        uint32_t x = 3, y = 5, z = 7, c0, c[4]; static volatile uint32_t chase[2];
        chase[0] = (uint32_t)(uintptr_t)&chase[0];
        for (int w = 0; w < 3; w++) { c0 = esp_cpu_get_cycle_count(); __asm__ volatile(".rept 100\n mul %0, %0, %1\n .endr" : "+r"(x) : "r"(y)); c[0] = esp_cpu_get_cycle_count() - c0; }
        for (int w = 0; w < 3; w++) { c0 = esp_cpu_get_cycle_count(); __asm__ volatile(".rept 50\n mul %0, %0, %2\n mul %1, %1, %2\n .endr" : "+r"(x), "+r"(z) : "r"(y)); c[1] = esp_cpu_get_cycle_count() - c0; }
        uint32_t ptr = chase[0];
        for (int w = 0; w < 3; w++) { c0 = esp_cpu_get_cycle_count(); __asm__ volatile(".rept 100\n lw %0, 0(%0)\n .endr" : "+r"(ptr)); c[2] = esp_cpu_get_cycle_count() - c0; }
        for (int w = 0; w < 3; w++) { c0 = esp_cpu_get_cycle_count(); __asm__ volatile(".rept 100\n add %0, %0, %1\n .endr" : "+r"(x) : "r"(y)); c[3] = esp_cpu_get_cycle_count() - c0; }
        char h[140]; snprintf(h, sizeof(h), "VFZBENCH lat x100: mul_dep %lu mul_2chain %lu lw_dep %lu add_dep %lu (%lu %lu)\n", (unsigned long)c[0], (unsigned long)c[1],
                              (unsigned long)c[2], (unsigned long)c[3], (unsigned long)x, (unsigned long)ptr);
        reply(h);
    }
    {   /* frame output pieces (VFZ header snprintf, ROM CRC-32 of 2200 bytes, ring-size memcpy), warm */
        uint8_t *buf = mem; uint32_t c0, c[3] = {0}; char hh[96]; int hl = 0; uint32_t crc = 0;
        for (int w = 0; w < 3; w++) {
            c0 = esp_cpu_get_cycle_count();
            hl = snprintf(hh, sizeof(hh), "VFZ %" PRIu32 " %" PRId64 " %u %u %" PRIu32 " %08" PRIx32 " %" PRId32 " %" PRId32 " %u %u\n", (uint32_t)123456, (int64_t)98765432101,
                          17u, 128u, (uint32_t)0, (uint32_t)0xdeadbeef, (int32_t)-1234, (int32_t)1345, 3u, 2200u);
            c[0] = esp_cpu_get_cycle_count() - c0;
            c0 = esp_cpu_get_cycle_count(); crc = esp_rom_crc32_le(0, buf, 2200); c[1] = esp_cpu_get_cycle_count() - c0;
            c0 = esp_cpu_get_cycle_count(); memcpy(buf + 2200, buf, 1100); c[2] = esp_cpu_get_cycle_count() - c0;
        }
        /* replacements: vfm_hdr (same text) and crcf (same CRC over every length 0..64 at every alignment, and 2200 bytes) */
        uint32_t d[3] = {0}; char hf[96]; int hn = 0; uint32_t crc2 = 0, sm = 0;
        for (int i = 0; i < 2200; i++) buf[i] = (uint8_t)(i * 37 + (i >> 5));
        crc = esp_rom_crc32_le(0, buf, 2200);
        for (int w = 0; w < 3; w++) {
            c0 = esp_cpu_get_cycle_count();
            hn = vfm_hdr(hf, true, 123456, 98765432101, 17, 128, 0, 0xdeadbeef, -1234, 1345, 3, 2200);
            d[0] = esp_cpu_get_cycle_count() - c0;
            c0 = esp_cpu_get_cycle_count(); crc2 = crcf(0, buf, 2200); d[1] = esp_cpu_get_cycle_count() - c0;
            c0 = esp_cpu_get_cycle_count(); sm = vfz_sum(buf, 2200); d[2] = esp_cpu_get_cycle_count() - c0;
        }
        unsigned bad = crc2 != crc;
        for (unsigned a = 0; a < 4; a++) for (unsigned n = 0; n <= 64; n++) bad += crcf(0x1234u, buf + a, n) != esp_rom_crc32_le(0x1234u, buf + a, n);
        const int64_t tv[4] = {0, 999999999, 1000000000, -98765432101};
        for (int i = 0; i < 4; i++) {
            char r1[96], r2[96];
            const int n1 = snprintf(r1, sizeof(r1), "VFL %" PRIu32 " %" PRId64 " %u %u %" PRIu32 " %08" PRIx32 " %" PRId32 " %" PRId32 " %u\n", (uint32_t)i * 4000000000u, tv[i],
                                    (unsigned)i, 64u, (uint32_t)i * 7, (uint32_t)i * 0x10f, (int32_t)(i - 2) * 100003, (int32_t)INT32_MIN + i, (unsigned)i);
            const int n2 = vfm_hdr(r2, false, (uint32_t)i * 4000000000u, tv[i], (unsigned)i, 64u, (uint32_t)i * 7, (uint32_t)i * 0x10f, (int32_t)(i - 2) * 100003,
                                   (int32_t)INT32_MIN + i, (unsigned)i, 0);
            bad += n1 != n2 || memcmp(r1, r2, (size_t)n1);
        }
        bad += hn != hl || memcmp(hf, hh, (size_t)hl);
        char h[200]; snprintf(h, sizeof(h), "VFZBENCH frame: snprintf %lu (len %d) crc32_2200B %lu memcpy_1100B %lu | vfm_hdr %lu crcf_2200B %lu vfz_sum_2200B %lu (%08lx) bad %u\n",
                              (unsigned long)c[0], hl, (unsigned long)c[1], (unsigned long)c[2], (unsigned long)d[0], (unsigned long)d[1], (unsigned long)d[2], (unsigned long)sm, bad);
        reply(h);
    }
    free(mem); free(sp);
    return true;
}
