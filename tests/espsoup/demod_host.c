/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 ESPsoup contributors / Peter Holzhauser
 *
 * Host harness for main/families/c5_c6_c61/demod_dsp.h (bit-exact with the device).
 * Reads raw dump words (u32 LE: I bits 0-9, Q bits 10-19, device orientation),
 * cuts them into engine blocks of <words> with <gap> samples dropped between
 * blocks (like the continuous engine), runs VFM or GFSK and writes the records.
 *
 *   demod_host vfm  in.u32 out.bin fin words gap D px std pol sel rate_Bps
 *   demod_host gfsk in.u32 out.bin fin words gap R sps mode len sync nbits maxerr chan okonly
 *   demod_host vfm1 / gfsk1 ...   same, but one single block (= VFMDATA / GFDATA on the device)
 *   demod_host vfmp in.u8 out.bin 0 bytes gap D px std pol sel rate_Bps [cseg every step col.bin]
 *                                                     PARLIO bytes at 40 MS/s (vf_block_p8), optional colour records
 *                                                     (VFMCOLOR: per record [u32 block][VC_REC + 2 * cseg]) to col.bin
 *   demod_host vfmb in.u8 out.bin 0 bytes gap D px std pol sel rate_Bps k
 *                                                     the same with the BitScrambler discriminator of VFMSRC 2
 *                                                     (bs_vfdisc.bsasm modelled bit-exactly, step window k = VBSK)
 *   demod_host bscmp in.u8 - 0 bytes 0 k              bins of vf_disc_bs (window k) against vf_disc_p8 per block:
 *                                                     rms of the CPU bins, rms / max of the difference, bins off by
 *                                                     more than half a cycle (wraps), as BSDISC on the device
 *
 * VFM output: per line [u32 block][VF_REC + px record].
 * GFSK output: per packet [u32 block][u32 pos][u16 n][u8 flags][u8 errs][i16 rssi10][i32 cfo][i32 dev] + n bytes.
 * Build: cc -O2 -o demod_host demod_host.c -I../../main/families/c5_c6_c61
 * (tests/test_espsoup_c5.py builds and runs it together with the node scripts).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <time.h>
#include <math.h>
#include "demod_dsp.h"

static uint32_t *load(const char *fn, size_t *n) {
    FILE *f = fopen(fn, "rb"); if (!f) { perror(fn); exit(1); }
    fseek(f, 0, SEEK_END); long sz = ftell(f); fseek(f, 0, SEEK_SET);
    uint32_t *w = malloc(sz); if (fread(w, 1, sz, f) != (size_t)sz) { perror("read"); exit(1); }
    fclose(f); *n = sz / 4; return w;
}

int main(int argc, char **argv) {
    if (argc < 7) { fprintf(stderr, "usage: see source\n"); return 2; }
    const char *mode = argv[1]; size_t nw; uint32_t *w = load(argv[2], &nw);
    FILE *fo = fopen(argv[3], "wb");
    unsigned fin = atoi(argv[4]), words = atoi(argv[5]), gap = atoi(argv[6]);
    int single = mode[strlen(mode) - 1] == '1';
    if (single) { words = (unsigned)nw; gap = 0; }
    clock_t t0 = clock();
    /* bs_vfdisc.bsasm model: one int8 step per 4 bytes (phase point 4g + 3), the program starts with p_prev = 0 */
    #define BS_STEPS(x, nbytes, k, d) do { unsigned qp_ = 0; for (unsigned g_ = 0; g_ < (nbytes) / 4; g_++) { \
        unsigned q_ = vf_q5(vf_ptab[(x)[4 * g_ + 3]]); (d)[g_] = (int8_t)vf_step5(q_, qp_, (k)); qp_ = q_; } } while (0)
    if (!strcmp(mode, "bscmp")) {
        const uint8_t *x = (const uint8_t *)w; size_t nx = nw * 4; int k = atoi(argv[7]);
        int16_t *va = malloc(words / 8 * 2), *vb = malloc(words / 8 * 2); int8_t *d = malloc(words / 4);
        double sc = 0, sd = 0; unsigned n = 0, maxd = 0, wraps = 0, pa = 0, pb = 0;
        for (size_t pos = 0; pos + words <= nx; pos += words) {
            if (!pos) { pa = vf_ptab[x[3]]; pb = vf_q5(pa); }
            BS_STEPS(x + pos, words, k, d);
            vf_disc_p8(x + pos, words / 8, vf_ptab, &pa, va);
            vf_disc_bs(x + pos, d, words / 8, vf_ptab, &pb, k, vb);
            for (unsigned b = 0; b < words / 8; b++) {
                int df = va[b] - vb[b]; unsigned ad = df < 0 ? -df : df;
                if (ad > maxd) maxd = ad;
                if (ad > 128) wraps++;
                sc += (double)va[b] * va[b]; sd += (double)df * df; n++;
            }
        }
        printf("BSCMP k %d bins %u rms_cpu %.2f rms_diff %.2f max %u wraps %u\n", k, n, n ? sqrt(sc / n) : 0, n ? sqrt(sd / n) : 0, maxd, wraps);
        return 0;
    }
    if (!strcmp(mode, "vfmp") || !strcmp(mode, "vfmb") || !strcmp(mode, "vfzp") || !strcmp(mode, "vfzb")) {   /* PARLIO bytes (40 MS/s, low nibble I, high nibble Q): vf_block_p8; vfz*: VFMZ records */
        const int bsm = mode[3] == 'b', zm = mode[2] == 'z';
        const uint8_t *x = (const uint8_t *)w; size_t nx = nw * 4;
        vf_t s; memset(&s, 0, sizeof(s));
        s.fin = 20000000; s.D = atoi(argv[7]); s.px = atoi(argv[8]); s.std_force = atoi(argv[9]); s.pol_force = atoi(argv[10]);
        s.sel = atoi(argv[11]); s.rate_Bps = atoi(argv[12]); s.src = 1;
        if (!vf_init(&s)) { fprintf(stderr, "bad vfm config\n"); return 2; }
        s.tab = vf_ptab; s.bins = malloc(sizeof(int16_t) * (VFP_KEEP + words / 8 + 4)); s.maxruns = 1024; s.runs = malloc(sizeof(vf_run_t) * s.maxruns); if (!getenv("VF_SLICE_REF")) { s.spfx = malloc(VF_SPFX * 4); s.spfxn = VF_SPFX; }
        unsigned maxl = (VFP_KEEP + words / 8) / 300 + 4; uint8_t *out = malloc(maxl * (VF_REC + s.px));
        static vc_t vc; FILE *fc = NULL; unsigned crec = 0;
        int8_t *bsd = NULL;
        if (bsm) { if (argc < 14) { fprintf(stderr, "vfmb: k missing\n"); return 2; } s.bsk = atoi(argv[13]); bsd = malloc(words / 4); }
        uint64_t z_se = 0, z_n = 0; uint32_t z_bad = 0, z_rec = 0;
        FILE *fzd = NULL;   /* VFZ_DEC=<file>: the decoded pixels of every record (checks other decoders) */
        if (zm) { s.z = 1; s.zbuf = calloc(1, 260); s.zscr = malloc(4 * 256 + 8); s.ztab = malloc(VFZ_TAB * 4); memset(s.ztag, 0xff, sizeof(s.ztag)); s.zrec = malloc(maxl * 2 * s.px); s.zg = 4 << 8; s.zest = (int32_t)(VFZ_REC + s.px / 2); if (getenv("VFZ_DEC")) fzd = fopen(getenv("VFZ_DEC"), "wb"); }
        if (!bsm && !zm && argc > 16 && atoi(argv[13]) > 0) {
            memset(&vc, 0, sizeof(vc)); vc.nseg = atoi(argv[13]); vc.every = atoi(argv[14]); vc.step = atoi(argv[15]);
            if (!vc_init(&vc)) { fprintf(stderr, "bad colour config\n"); return 2; }
            crec = VC_REC + 2 * vc.nseg; vc.max = maxl; vc.out = malloc(maxl * crec); vc.wt = malloc(4 * VC_WT); s.vc = &vc;
            fc = fopen(argv[16], "wb");
        }
        uint32_t blk = 0; size_t pos = 0; unsigned g = 0;
        while (pos + words <= nx) {
            int64_t t16 = (int64_t)pos * 2 / 5;                 /* 40 MS/s: 2/5 of 1/16 us per byte */
            if (s.vc) vc.n = 0;
            if (bsm) { BS_STEPS(x + pos, words, s.bsk, bsd); s.bsd = bsd; }
            unsigned nl = vf_block_p8(&s, x + pos, words, g, t16, out, maxl);
            if (zm) {   /* every record decoded by vfz_dec must equal the encoder's decoded pixels; error against the input */
                const uint8_t *r = out; uint8_t dec[256];
                for (unsigned j = 0; j < nl; j++) {
                    unsigned len = r[6];
                    if (vfz_dec(r + VFZ_REC, len, s.px, dec) || memcmp(dec, s.zrec + j * 2 * s.px + s.px, s.px)) z_bad++;
                    for (unsigned i = 0; i < s.px; i++) { int d = (int)dec[i] - s.zrec[j * 2 * s.px + i]; z_se += (uint64_t)(d * d); }
                    z_n += s.px; z_rec++;
                    if (fzd) fwrite(dec, 1, s.px, fzd);
                    r += VFZ_REC + len;
                }
                if ((unsigned)(r - out) != s.obytes) z_bad++;
                fwrite(out, 1, s.obytes, fo);
            } else for (unsigned j = 0; j < nl; j++) { fwrite(&blk, 4, 1, fo); fwrite(out + j * (VF_REC + s.px), 1, VF_REC + s.px, fo); }
            if (fc) for (unsigned j = 0; j < vc.n; j++) { fwrite(&blk, 4, 1, fc); fwrite(vc.out + j * crec, 1, crec, fc); }
            pos += words + gap; g = gap; blk++;
        }
        printf("VFM blocks %u lines %u sync %u fly %u out %u drop_rate %u drop_cut %u vbi %u vsyncs %u relocks %u acq %u pol %d std %d qs %u tip16 %d blank16 %d T16 %d\n",
               s.blocks, s.lines, s.l_sync, s.l_fly, s.l_out, s.l_drop_rate, s.l_drop_cut, s.l_vbi, s.vsyncs, s.relocks, s.acq, s.pol, s.std, s.qs, s.tip16, s.blank16, s.T16);
        if (fzd) fclose(fzd);
        if (zm) printf("VFZ records %u bad %u bytes_per_line %.2f q_mean %.2f retry %u psnr_db %.2f\n", z_rec, z_bad, s.z_lines ? (double)s.z_bytes / s.z_lines : 0.0,
                       s.z_lines ? (double)s.z_qsum / s.z_lines : 0.0, s.z_retry, z_n && z_se ? 10.0 * log10(65025.0 * (double)z_n / (double)z_se) : 99.0);
        if (fc) {
            printf("VFC lines %u ref2 %u weak %u drop_rate %u drop_full %u drop_cut %u pre %u P %u segb %u sgr %u cyc %llu\n", vc.lines, vc.ref2, vc.weak,
                   vc.drop_rate, vc.drop_full, vc.drop_cut, vc.pre, vc.P, vc.segb, vc.sgr, (unsigned long long)s.cyc_color);
            fclose(fc);
        }
    } else if (!strncmp(mode, "vfm", 3)) {
        vf_t s; memset(&s, 0, sizeof(s));
        s.fin = fin; s.D = atoi(argv[7]); s.px = atoi(argv[8]); s.std_force = atoi(argv[9]); s.pol_force = atoi(argv[10]);
        s.sel = atoi(argv[11]); s.rate_Bps = atoi(argv[12]);
        if (!vf_init(&s)) { fprintf(stderr, "bad vfm config\n"); return 2; }
        s.tab = vf_atan_tab; s.bins = malloc(sizeof(int16_t) * (words / s.B + 4)); s.maxruns = 1024; s.runs = malloc(sizeof(vf_run_t) * s.maxruns); if (!getenv("VF_SLICE_REF")) { s.spfx = malloc(VF_SPFX * 4); s.spfxn = VF_SPFX; }
        unsigned maxl = words / (s.B * 300) + 4; uint8_t *out = malloc(maxl * (VF_REC + s.px));
        uint32_t blk = 0; size_t pos = 0; unsigned g = 0;
        while (pos + words <= nw) {
            int64_t t_us = (int64_t)pos * 1000000 / fin;
            unsigned nl = vf_block(&s, w + pos, words, g, t_us, out, maxl);
            for (unsigned j = 0; j < nl; j++) { fwrite(&blk, 4, 1, fo); fwrite(out + j * (VF_REC + s.px), 1, VF_REC + s.px, fo); }
            pos += words + gap; g = gap; blk++;
        }
        printf("VFM blocks %u lines %u sync %u fly %u out %u drop_rate %u drop_cut %u vbi %u vsyncs %u relocks %u acq %u pol %d std %d qs %u tip16 %d blank16 %d T16 %d\n",
               s.blocks, s.lines, s.l_sync, s.l_fly, s.l_out, s.l_drop_rate, s.l_drop_cut, s.l_vbi, s.vsyncs, s.relocks, s.acq, s.pol, s.std, s.qs, s.tip16, s.blank16, s.T16);
    } else {
        gf_t g; memset(&g, 0, sizeof(g));
        g.fin = fin; g.R = atoi(argv[7]); g.sps = atoi(argv[8]); g.mode = atoi(argv[9]); g.len = atoi(argv[10]);
        g.sync = (uint32_t)strtoul(argv[11], NULL, 16); g.nbits = atoi(argv[12]); g.maxerr = atoi(argv[13]); g.chan = atoi(argv[14]); g.okonly = atoi(argv[15]);
        if (!gf_init(&g)) { fprintf(stderr, "bad gfsk config\n"); return 2; }
        uint8_t bits[GF_MAXBITS]; static int32_t sbuf[GF_SBUF]; g.bits = bits; g.sbuf = sbuf;
        uint32_t hits[256]; gf_pkt_t pk[64]; static uint8_t pool[8192];
        uint32_t blk = 0; size_t pos = 0;
        while (pos + words <= nw) {
            unsigned np = gf_block(&g, w + pos, words, hits, 256, pk, 64, pool, sizeof(pool));
            for (unsigned j = 0; j < np; j++) {
                uint32_t p = (uint32_t)pos + pk[j].pos;
                fwrite(&blk, 4, 1, fo); fwrite(&p, 4, 1, fo); fwrite(&pk[j].n, 2, 1, fo); fwrite(&pk[j].flags, 1, 1, fo); fwrite(&pk[j].errs, 1, 1, fo);
                fwrite(&pk[j].rssi10, 2, 1, fo); fwrite(&pk[j].cfo_hz, 4, 1, fo); fwrite(&pk[j].dev_hz, 4, 1, fo); fwrite(pool + pk[j].off, 1, pk[j].n, fo);
            }
            pos += words + gap; blk++;
        }
        printf("GFSK blocks %u hits %u hit_ovf %u pkts %u crc_ok %u trunc %u rejected %u pool_ovf %u\n",
               g.blocks, g.hits, g.hit_ovf, g.pkts, g.crc_ok, g.trunc, g.rejected, g.pool_ovf);
    }
    fprintf(stderr, "host time %.1f ms for %zu samples\n", (clock() - t0) * 1000.0 / CLOCKS_PER_SEC, nw);
    fclose(fo);
    return 0;
}
