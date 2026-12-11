# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ESPsoup contributors
"""One short session with a live analog transmitter for the BitScrambler discriminator (VFMSRC 2, firmware built with
-DC5_BS_PROBE=ON).  Keeps the transmitter time short (~1.5 min) and stores everything for offline work:

python tools/bs_session.py /dev/ttyACM0 <carrier_MHz> <out_dir> [--gain auto|N] [--seconds 6] [--snaps 12]
                           [--disc 0,4,6,8] [--px 128] [--runs 1:0,2:0]

  1. LO = carrier - 2 MHz, gain: the largest of 50..0 whose PLEVEL peak stays below 300 (10-bit), or --gain
  2. raw PARLIO snapshots (PCAP 65532, window from PLEVEL) -> out_dir/pcap_NN.u8  (demod_host vfmp / vfmb / bscmp)
  3. BSDISC for the step windows k = 0, 4, 6, 8 (device check + bins against the CPU discriminator)
  4. VFM for each src:k[:z] of --runs (z 1 = compressed records, VFMZ) (1 = CPU, 2 = BitScrambler, 3 = BitScrambler pipeline with the CPU discriminator)
     and each --px: statistics (VBSTAT/VBSHADOW: live BitScrambler bins against vf_disc_p8) and one picture
     of the last field of each run -> out_dir/vfm_<src>_k<k>_px<px>.pgm (no dependencies)
  Everything the device answered goes to out_dir/session.log.
"""
import argparse, os, re, sys, time
import serial
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


class Dev:
    def __init__(self, port, log):
        self.s = serial.Serial(port, 115200, timeout=0.2); time.sleep(0.5); self.s.reset_input_buffer(); self.log = log

    def ask(self, cmd, wait=0.6, end=None, timeout=8):
        self.s.reset_input_buffer(); self.s.write((cmd + "\n").encode())
        t0, buf = time.time(), b""
        while time.time() - t0 < timeout:
            buf += self.s.read(self.s.in_waiting or 1)
            if end is None and time.time() - t0 >= wait: break
            if end is not None and end.encode() in buf and buf.endswith(b"\n"): break
        r = buf.decode(errors="replace").strip()
        self.log(f"> {cmd}\n{r}")
        return r

    def raw(self, cmd, seconds):
        self.s.reset_input_buffer(); self.s.write((cmd + "\n").encode())
        t0, buf = time.time(), bytearray()
        while time.time() - t0 < seconds: buf += self.s.read(65536)
        self.s.write(b"STOP\n"); t1 = time.time()
        while time.time() - t1 < 4:
            buf += self.s.read(65536)
            if b"END VFM" in buf[-400:]: break
        return bytes(buf)

    def pcap(self, n=65532):
        self.s.reset_input_buffer(); self.s.write(f"PCAP {n}\n".encode())
        buf, t0 = b"", time.time()
        while b"\n" not in buf and time.time() - t0 < 5: buf += self.s.read(1)
        h = buf.decode(errors="replace").split()
        if not h or h[0] != "PDATA": raise RuntimeError("PCAP: " + buf.decode(errors="replace"))
        need = int(h[1]); data = b""
        while len(data) < need and time.time() - t0 < 10: data += self.s.read(need - len(data))
        return data, buf.decode().strip()


FRAME_BAD = [0, 0]   # VFZ frames checked, with a wrong sum (frame_sum)


def vfl_records(buf):
    """(px, list of (line, flags, fieldcnt, pixels)) from the VFL or VFZ (compressed, VFMZ) frames of a VFM run."""
    out, px, pos = [], 0, 0
    while True:
        i, iz = buf.find(b"VFL ", pos), buf.find(b"VFZ ", pos)
        if iz >= 0 and (i < 0 or iz < i):
            j = buf.find(b"\n", iz)
            if j < 0: break
            f = buf[iz:j].split()
            try: n, px, nb = int(f[3]), int(f[4]), int(f[10])
            except (IndexError, ValueError): pos = iz + 4; continue
            if j + 1 + nb > len(buf): break
            from vfz import decode_records, frame_sum
            FRAME_BAD[0] += 1
            try:
                if frame_sum(buf[j + 1:j + 1 + nb]) != int(f[6], 16): FRAME_BAD[1] += 1; pos = j + 1 + nb; continue
            except ValueError: pass
            try: out += [(l, fl, fc, p) for l, fl, fc, _t, p in decode_records(buf[j + 1:j + 1 + nb], n, px)]
            except ValueError: pass
            pos = j + 1 + nb; continue
        if i < 0: break
        j = buf.find(b"\n", i)
        if j < 0: break
        f = buf[i:j].split()
        try: n, px = int(f[3]), int(f[4])
        except (IndexError, ValueError): pos = i + 4; continue
        rec = 8 + px; p = j + 1
        if p + n * rec > len(buf): break
        for k in range(n):
            r = buf[p + k * rec:p + (k + 1) * rec]
            out.append((r[0] | r[1] << 8, r[2], r[3], r[8:]))
        pos = p + n * rec
    return px, out


def write_pgm(path, px, recs, rows=525, scale=None):
    """Newest record of every line number (ITU), interlaced order; line numbers 0 (no vertical lock) are skipped."""
    scale = scale or max(1, 384 // max(px, 1))
    pic = {}
    for line, flags, fc, pix in recs:
        if 1 <= line <= rows: pic[line] = pix
    if not pic: return 0
    half = (rows + 1) // 2
    order = [l for pair in zip(range(1, half + 1), range(half + 1, rows + 1)) for l in pair]
    img = bytearray()
    for l in order:
        p = pic.get(l, bytes(px))
        img += bytes(min(255, v) for v in p for _ in range(scale))
    with open(path, "wb") as f:
        f.write(f"P5 {px * scale} {len(order)} 255\n".encode()); f.write(img)
    return len(pic)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port"); ap.add_argument("carrier", type=float); ap.add_argument("out")
    ap.add_argument("--gain", default="auto"); ap.add_argument("--seconds", type=float, default=6); ap.add_argument("--snaps", type=int, default=12)
    ap.add_argument("--disc", default="0,4,6,8"); ap.add_argument("--px", default="128"); ap.add_argument("--runs", default="1:0,2:0")
    ap.add_argument("--kbps", type=int, default=800)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    lf = open(os.path.join(a.out, "session.log"), "a")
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
    for k in range(a.snaps):
        data, h = d.pcap()
        open(os.path.join(a.out, f"pcap_{k:02d}.u8"), "wb").write(data); log(h)
        time.sleep(0.05)
    d.ask("PLSB AUTO")
    say(f"{a.snaps} snapshots saved")
    for k in [int(v) for v in a.disc.split(",") if v]: say(d.ask(f"BSDISC {k}", end="BSDISC", timeout=8))
    runs = [tuple(int(t) for t in r.split(":")) + (0,) for r in a.runs.split(",") if r]   # src:k[:z]
    for px in [int(v) for v in a.px.split(",") if v]:
        for src, k, z, *_ in runs:
            d.ask(f"VFMSRC {src}"); d.ask(f"VBSK {k}"); d.ask(f"VFMZ {z}")
            buf = d.raw(f"VFM 2 2 {px} 0 0 1 {a.kbps}", a.seconds)
            tag = f"vfm_{src}_k{k}{'_z' if z else ''}_px{px}"
            open(os.path.join(a.out, tag + ".bin"), "wb").write(buf)
            end = re.search(rb"END VFM[^\n]*", buf); ok = re.search(rb"OK VFM[^\n]*", buf)
            FRAME_BAD[0] = FRAME_BAD[1] = 0
            pxr, recs = vfl_records(buf)
            nrow = write_pgm(os.path.join(a.out, tag + ".pgm"), pxr or px, recs[-2000:]) if recs else 0
            say(f"src {src} k {k} z {z} px {px}: {len(recs)} lines ({len(recs) / a.seconds:.0f}/s), {len(buf) / a.seconds / 1000:.0f} kB/s, "
                f"picture rows {nrow}{f', VFZ frames {FRAME_BAD[0]} bad sum {FRAME_BAD[1]}' if z else ''} | {(end.group(0).decode() if end else 'no END')}")
            for q in ("PSTAT?", "DSTAT?") + (("VBSTAT?",) if src >= 2 else ()) + (("VFMZ?",) if z else ()): say(d.ask(q))
    d.ask("VFMSRC 1"); d.ask("VBSK 0"); d.ask("VFMZ 0")
    say("done")


if __name__ == "__main__":
    sys.exit(main())
