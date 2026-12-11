#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ESPsoup contributors
"""Short colour video of a live analog FPV transmitter (ESP32-C5, VFM with VFMZ luma and VFMCOLOR colour).

  record:  python tools/vfm_video.py record /dev/ttyACM0 <carrier_MHz> <out_prefix> [--seconds 8] [--px 128] [--kbps 850]
                                     [--nseg 16] [--every 0] [--step 2] [--gain auto|N] [--src 2]
           stores the raw device stream (<out>.bin) and the device statistics (<out>.log), then renders as below
  render:  python tools/vfm_video.py render <out>.bin <out_prefix> [--fps 29.97] [--width 640] [--acc]

Rendering: the luma lines (VFZ/VFL) and the coarse colour lines (VFC) go into vfm_color_view.Picture in stream order;
a frame is written whenever the field count of the luma records has advanced by two (one interlaced frame), so the
video runs at the transmitter's frame rate.  Lines that did not arrive keep the previous field's.  PNG frames ->
ffmpeg (H.264) -> <out>.mp4, plus <out>_last.png.
"""
import argparse, os, re, subprocess, sys, tempfile, time, zlib
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def record(a):
    import serial
    from bs_session import Dev
    lf = open(a.out + ".log", "w")
    def log(t): lf.write(t + "\n"); lf.flush()
    def say(t): print(t, flush=True); log("# " + t)
    d = Dev(a.port, log)
    say(d.ask("FWOPT?"))
    lo = int(round(a.carrier - 2)); d.ask(f"FREQ {lo}")
    if a.gain == "auto":
        gain = 0
        for g in (50, 40, 30, 20, 10, 0):
            d.ask(f"GAIN MANUAL {g}"); r = d.ask("PLEVEL?", wait=0.5)
            m = re.search(r"PLEVEL (\d+) (\d+)", r)
            if m and int(m.group(2)) < 300: gain = g; break
    else: gain = int(a.gain)
    d.ask(f"GAIN MANUAL {gain}")
    m = re.search(r"PLEVEL (\d+) (\d+)", d.ask("PLEVEL?", wait=0.5)); lsb = int(m.group(1)) if m else 6
    say(f"LO {lo} MHz gain {gain} window lsb {lsb} (peak {m.group(2) if m else '?'})")
    d.ask(f"PLSB {lsb}")
    d.ask(f"VFMSRC {a.src}"); d.ask("VBSK 0"); d.ask("VFMZ 1")
    cmd = f"VFM 2 2 {a.px} 0 0 1 {a.kbps}" + (f" {a.nseg} {a.every} {a.step}" if a.nseg else "")   # --nseg 0: luma only
    say("> " + cmd)
    buf = d.raw(cmd, a.seconds)
    open(a.out + ".bin", "wb").write(buf)
    end = re.search(rb"END VFM[^\n]*", buf); ok = re.search(rb"OK VFM[^\n]*", buf)
    say((ok.group(0).decode() if ok else "no OK VFM: " + buf[:80].decode(errors="replace")) + " | " + (end.group(0).decode() if end else "no END"))
    for q in ("PSTAT?", "DSTAT?", "VFMZ?"): say(d.ask(q))
    d.ask("VFMSRC 1"); d.ask("VFMZ 0")
    say(f"{len(buf) / a.seconds / 1000:.0f} kB/s recorded -> {a.out}.bin")
    return a.out + ".bin"


def frames(buf):
    """yield ('L', records) / ('C', records) in stream order"""
    import vfm_color_view as V
    from vfz import frame_sum
    pos = 0; bad = 0
    while True:
        j = buf.find(b"\n", pos)
        if j < 0: break
        f = buf[pos:j].split(); pos = j + 1
        if not f: continue
        t = f[0]
        try:
            if t == b"VFZ":
                n, p, nb = int(f[3]), int(f[4]), int(f[10]); data = buf[pos:pos + nb]; pos += nb
                if len(data) < nb: break
                if frame_sum(data) != int(f[6], 16): bad += 1; continue
                yield "L", int(f[9]), p, V.parse_luma_z(data, n, p)
            elif t == b"VFL":
                n, p = int(f[3]), int(f[4]); nb = n * (8 + p); data = buf[pos:pos + nb]; pos += nb
                if len(data) < nb: break
                if zlib.crc32(data) != int(f[6], 16): bad += 1; continue
                yield "L", int(f[9]), p, V.parse_luma(data, n, p)
            elif t == b"VFC":
                n, ns = int(f[3]), (int(f[4]) - 2) // 2; nb = n * (10 + 2 * ns); data = buf[pos:pos + nb]; pos += nb
                if len(data) < nb: break
                if zlib.crc32(data) != int(f[6], 16): bad += 1; continue
                yield "C", ns, 0, V.parse_color(data, n, ns)
        except (ValueError, IndexError):
            continue
    if bad: print("frames with a bad check:", bad)


def render(a, path):
    import numpy as np
    from PIL import Image
    import vfm_color_view as V
    buf = open(path, "rb").read()
    td = tempfile.mkdtemp(prefix="vfmvid_")
    pic = None; nseg = None; fc0 = None; nf = 0; nl = nc = 0; last = None
    pend = []   # colour records before the picture exists
    for kind, x, p, recs in frames(buf):
        if kind == "C":
            nseg = x; nc += len(recs)
            if pic is None: pend += recs; continue
            for C in recs: pic.add_color(C)
            continue
        st = x
        if pic is None:
            if not st & 1: continue
            pic = V.Picture(p, nseg or 16, ntsc=bool(st & 4)); pic.vsmooth = a.vsmooth
            for C in pend: pic.add_color(C)
            pend = []
        for L in recs:
            pic.add_luma(L); nl += 1
            if not L["flags"] & V.VF_VLOCK: continue
            fc = L["fc"]
            if fc0 is None: fc0 = fc
            if (fc - fc0) % 256 >= 2:          # two more fields: one frame
                fc0 = fc
                rgb = (pic.rgb(acc=a.acc) * 255).astype(np.uint8)
                last = Image.fromarray(rgb).resize((a.width, pic.rows), Image.BILINEAR)
                last.save(os.path.join(td, f"{nf:05d}.png")); nf += 1
    if not nf:
        raise SystemExit(f"no frames (luma lines {nl}, colour lines {nc})")
    out = a.out + ".mp4"
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(a.fps), "-i", os.path.join(td, "%05d.png"),
                    "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "16", out], check=True)
    last.save(a.out + "_last.png")
    for fn in os.listdir(td): os.remove(os.path.join(td, fn))
    os.rmdir(td)
    print(f"{nf} frames ({nf / a.fps:.1f} s), luma lines {nl}, colour lines {nc} -> {out}")
    return out


def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="mode", required=True)
    r = sp.add_parser("record"); r.add_argument("port"); r.add_argument("carrier", type=float); r.add_argument("out")
    r.add_argument("--seconds", type=float, default=8); r.add_argument("--px", type=int, default=128); r.add_argument("--kbps", type=int, default=850)
    r.add_argument("--nseg", type=int, default=16); r.add_argument("--gain", default="auto")
    r.add_argument("--every", type=int, default=0, help="colour on every n-th line (0: automatic)")
    r.add_argument("--step", type=int, default=2, help="colour from the phase of every step-th byte (1, 2, 4)"); r.add_argument("--src", type=int, default=2)
    s = sp.add_parser("render"); s.add_argument("bin"); s.add_argument("out")
    for x in (r, s):
        x.add_argument("--fps", type=float, default=30000 / 1001); x.add_argument("--width", type=int, default=640)
        x.add_argument("--acc", action="store_true", help="automatic colour control (chroma by nominal / measured burst)")
        x.add_argument("--vsmooth", type=int, default=6)
    a = ap.parse_args()
    if a.mode == "record":
        path = record(a)
        render(a, path)
    else:
        render(a, a.bin)


if __name__ == "__main__":
    main()
