#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ESPsoup contributors
"""Simulated NTSC FM video with fades for the ESP32-C5 PARLIO path (VFM sync and the adaptive window, PWIN).

  gen:    python tools/vfm_fade.py gen <out.u8> <profile> [--sigma 2] [--lsb 4] [--adapt] [--dc 0,0] [--seed 7]
          profile: comma list of <seconds>:<C/N dB>[:<ramp s>], e.g. 0.2:31,0.15:9:0.03,0.2:31:0.03
          C/N: carrier against the receiver noise floor per 40 MS/s sample (sigma, 10-bit LSB; measured ~2 without
          a carrier).  Output: 40 MS/s bytes, low nibble I[lsb+3:lsb], high nibble Q (device orientation), as the
          PARLIO capture.  --lsb: the window (fixed), or the start window with --adapt (the device's control:
          parlio_cap.h pc_win_step, measured on the block two blocks behind the capture).
  score:  python tools/vfm_fade.py score <records.bin> <px> <seconds> [--fields]
          records of `demod_host vfmb <u8> <out> 0 8192 0 2 <px> 0 0 1 0 0` (u32 block + VFL record) against the
          generated timing: vertically locked lines, lines with a wrong line number, fields (240 active lines)
          with >= 200 correct lines.

Example (fixed lsb 4 vs adaptive, fades to 16 .. 7 dB and a dropout):
  P=0.15:31,0.15:16:0.03,0.1:31:0.03,0.15:12:0.03,0.1:31:0.03,0.15:9:0.03,0.1:31:0.03,0.15:7:0.03,0.1:31:0.03,0.1:-5:0.01,0.45:31:0.01
  python tools/vfm_fade.py gen fx.u8 $P;  python tools/vfm_fade.py gen ad.u8 $P --adapt
"""
import argparse, sys
import numpy as np

T = 1 / 15734.264; NL = 525; FS = 40e6; T0 = 0.0123


def _halves(L):
    if L <= 3 or 7 <= L <= 9 or L in (264, 265, 270, 271): return 'EE'
    if 4 <= L <= 6 or L in (267, 268): return 'BB'
    if L == 266: return 'EB'
    if L == 269: return 'BE'
    if L == 272: return 'E-'
    if L == 263: return 'SE'
    return 'S-'


_CODES = np.zeros((NL + 1, 2), np.int8)       # half-line pulse pattern: 0 none, 1 sync, 2 equalising, 3 broad
for _l in range(1, NL + 1):
    for _h in range(2): _CODES[_l, _h] = '-SEB'.index(_halves(_l)[_h])
_BARS = np.array([1.0, 0.886, 0.701, 0.587, 0.413, 0.299, 0.114, 0.0]) * 0.7
_RGB = np.array([(1, 1, 1), (1, 1, 0), (0, 1, 1), (0, 1, 0), (1, 0, 1), (1, 0, 0), (0, 0, 1), (0, 0, 0)], float)
_BU = 0.493 * (_RGB[:, 2] - _BARS / 0.7) * 0.7; _BV = 0.877 * (_RGB[:, 0] - _BARS / 0.7) * 0.7
FSC = 3579545.45
CHROMA = 0.0                                    # --chroma: bar saturation (1 = 100 % bars), burst 0.143 V


def composite(t):
    """NTSC composite (V, blank 0, sync -0.3, white 0.7), interlaced, bars + ramp + a moving diagonal; t in s"""
    ta = t; t = np.mod(t, NL * T)
    idx = np.floor(t / T).astype(np.int64); L = idx + 1; tl = t - idx * T; half = T / 2
    h = (tl >= half).astype(np.int64); th = tl - h * half
    cc = _CODES[L, h]; out = np.zeros_like(t)
    B = cc == 3; out[B] = np.where(th[B] < half - 4.7e-6, -0.3, 0.0)
    E = cc == 2; out[E] = np.where(th[E] < 2.35e-6, -0.3, 0.0)
    S = (_CODES[L, 0] == 1) & ~B & ~E
    out[S & (tl < 4.7e-6)] = -0.3
    act0, actL = 9.4e-6, 52.6e-6
    f1 = (L >= 22) & (L <= 261); f2 = (L >= 285) & (L <= 524)
    row = np.where(f1, L - 22, L - 285); rows = 240
    pic = S & (f1 | f2) & (tl >= act0) & (tl < act0 + actL)
    u = (tl[pic] - act0) / actL; r = row[pic]
    bk = np.minimum(7, (u * 8).astype(int)); bar = r < rows * 2 / 3
    v = np.where(bar, _BARS[bk], 0.7 * u)
    if CHROMA:   # U sin + V cos of a phase-continuous subcarrier; the burst on -U (180 deg)
        w = 2 * np.pi * FSC * ta[pic]
        v = v + np.where(bar, CHROMA * (_BU[bk] * np.sin(w) + _BV[bk] * np.cos(w)), 0.0)
    v = np.where(np.abs(u - (r % rows) / rows) < 0.012, np.where(v > 0.35, 0.0, 0.7), v)
    out[pic] = v
    if CHROMA:
        bu = S & (L > 9) & (L != 263) & (L < 525) & (tl >= 5.3e-6) & (tl < 7.8e-6)
        out[bu] += -0.143 * np.sin(2 * np.pi * FSC * ta[bu])
    return out


def profile(spec, t):
    pts = []; tcur = 0.0
    for k, item in enumerate(spec.split(',')):
        p = item.split(':'); dur, cn = float(p[0]), float(p[1]); ramp = float(p[2]) if len(p) > 2 else 0.01
        pts.append((0.0 if k == 0 else tcur + min(ramp, dur), cn))
        tcur += dur; pts.append((tcur, cn))
    return np.interp(t, [a for a, _ in pts], [b for _, b in pts]), tcur


class Window:
    """parlio_cap.h pc_win_step: every 256th byte of every 4th block, mean R^2 (codes, cell centres) and edge codes
    (-8, 7; I and Q apart); coarser when R^2 > 44 or > 1 edge code of 64, finer when R^2 < 6.25 and none; lsb 1..6"""
    def __init__(self, lsb, delay=2):
        self.lsb, self.delay, self.q, self.hold, self.blocks, self.changes, self.n = lsb, delay, [], 0, {}, 0, 0
        n = np.arange(16); i = np.where(n > 7, n - 16, n)
        self.r2 = (2 * i + 1) ** 2; self.ext = ((i == -8) | (i == 7)).astype(int)

    def block(self, bb):
        self.blocks[self.lsb] = self.blocks.get(self.lsb, 0) + 1
        self.q.append(bb[::256])
        if len(self.q) <= self.delay: return
        x = self.q.pop(0)
        if self.hold: self.hold -= 1; return
        self.n += 1
        if self.n & 3: return
        lo, hi = x & 15, x >> 4
        r2 = int(self.r2[lo].sum() + self.r2[hi].sum()); ext = int(self.ext[lo].sum() + self.ext[hi].sum())
        if (r2 > 44 * 128 or ext > 1) and self.lsb < 6: self.lsb += 1
        elif r2 < 800 and ext == 0 and self.lsb > 1: self.lsb -= 1
        else: return
        self.changes += 1; self.hold = 1; self.q.clear()


def gen(a):
    global CHROMA; CHROMA = a.chroma
    sigma = a.sigma; dci, dcq = (float(x) for x in a.dc.split(','))
    win = Window(a.lsb) if a.adapt else None
    _, total = profile(a.profile, np.array([0.0]))
    N = int(total * FS) // 8192 * 8192
    rng = np.random.default_rng(a.seed)
    sg = 0.05e-6 * FS; H = int(np.ceil(4 * sg)); k = np.arange(-H, H + 1); taps = np.exp(-0.5 * (k / sg) ** 2); taps /= taps.sum()
    vref = composite((22 + 9) * T + np.arange(6400) / 6400 * T).mean()
    off, dev = 1.0e6, 3.0e6; ph = 0.0; CH = 1 << 20
    with open(a.out, 'wb') as f:
        for s0 in range(0, N, CH):
            n = min(CH, N - s0)
            v = np.convolve(composite(T0 + np.arange(s0 - H, s0 + n + H) / FS), taps, 'valid')
            phase = ph + np.cumsum(2 * np.pi * (off + 2 * dev * (v - vref)) / FS); ph = phase[-1] % (2 * np.pi)
            cn, _ = profile(a.profile, np.arange(s0, s0 + n) / FS)
            A = sigma * np.sqrt(2) * 10 ** (cn / 20)
            I = A * np.cos(phase) + sigma * rng.standard_normal(n) + dci
            Q = A * np.sin(phase) + sigma * rng.standard_normal(n) + dcq
            qi = np.clip(np.round(I), -512, 511).astype(np.int64); qq = np.clip(np.round(-Q), -512, 511).astype(np.int64)
            b = np.empty(n, np.uint8)
            for k0 in range(0, n, 8192):
                st = 1 << (win.lsb if win else a.lsb)
                bb = ((np.floor_divide(qi[k0:k0 + 8192], st) & 15) | ((np.floor_divide(qq[k0:k0 + 8192], st) & 15) << 4)).astype(np.uint8)
                b[k0:k0 + 8192] = bb
                if win: win.block(bb)
            f.write(b.tobytes())
    print(f"{N} bytes, {N / FS:.3f} s" + (f", blocks per window lsb {dict(sorted(win.blocks.items()))}, changes {win.changes}" if win else ""))


def score(a):
    px = a.px; R = 12 + px; buf = open(a.records, 'rb').read(); n = len(buf) // R
    r = np.frombuffer(buf[:n * R], np.uint8).reshape(n, R)
    line = r[:, 4].astype(int) | r[:, 5].astype(int) << 8; fl = r[:, 6]
    t = (r[:, 8].astype(np.int64) | r[:, 9].astype(np.int64) << 8 | r[:, 10].astype(np.int64) << 16 | r[:, 11].astype(np.int64) << 24) / 16e6
    vl = (fl & 8) != 0; vbi = (fl & 4) != 0
    truth = (np.floor((T0 + t + 1e-6) / T).astype(np.int64) % NL) + 1
    good = vl & ~vbi & (line == truth)
    field = np.floor((T0 + t) / (T * NL / 2)).astype(np.int64)
    nf = int(a.seconds / (T * NL / 2)); f0 = int(np.floor(T0 / (T * NL / 2)))
    cnt = np.bincount(field[good], minlength=f0 + nf + 2)[f0 + 1: f0 + nf]
    print(f"records {n} vlocked {int(vl.sum())} wrong_line {int(np.sum(vl & (line != truth)))} correct {int(good.sum())} "
          f"fields_ok {int(np.sum(cnt >= 200))}/{len(cnt)}")
    if a.fields: print(" ".join(f"{int(c):3d}" for c in cnt))


def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="mode", required=True)
    g = sp.add_parser("gen"); g.add_argument("out"); g.add_argument("profile")
    g.add_argument("--sigma", type=float, default=2.0); g.add_argument("--lsb", type=int, default=4)
    g.add_argument("--adapt", action="store_true"); g.add_argument("--dc", default="0,0"); g.add_argument("--seed", type=int, default=7)
    g.add_argument("--chroma", type=float, default=0.0, help="NTSC colour: bar saturation (1 = 100 %%) and a burst")
    s = sp.add_parser("score"); s.add_argument("records"); s.add_argument("px", type=int); s.add_argument("seconds", type=float)
    s.add_argument("--fields", action="store_true")
    a = ap.parse_args()
    gen(a) if a.mode == "gen" else score(a)


if __name__ == "__main__":
    main()
