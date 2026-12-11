#!/usr/bin/env python3
"""Replay a PARLIO capture (40 MS/s bytes, as tests/espsoup/demod_host reads them) through the device's live VFMSRC 2
path (DMLOAD + DMP8: vf_block_p8 with the BitScrambler steps from the CPU model) and compare the output bytes with the
host build (demod_host vfzb / vfmb, 8192-byte blocks).  Prints the device cycles per input byte of the discriminator,
line logic and slicer (+ encoder), and the line-logic profile (H-sync edge search, vertical-sync tests, tip/blank).

  tools/dmp8.py /dev/ttyACM0 capture.u8 [--args "2 128 2 0 1 850"] [--k 0] [--z 1] [--host build/demod_host]
"""
import argparse, os, subprocess, sys, tempfile, time, zlib

import serial


class Dev:
    def __init__(self, port):
        self.s = serial.Serial(); self.s.port, self.s.baudrate, self.s.timeout = port, 2000000, 0.05
        self.s.dtr = False; self.s.rts = False; self.s.open(); self.buf = bytearray()
        time.sleep(2.0); self.s.reset_input_buffer()   # (opening may reset the board: let it boot)

    def _fill(self, dl):
        c = self.s.read(self.s.in_waiting or 1)
        if c: self.buf += c
        elif time.time() > dl: raise TimeoutError("serial timeout")

    def read(self, n, timeout=10):
        dl = time.time() + timeout
        while len(self.buf) < n: self._fill(dl)
        out, self.buf = bytes(self.buf[:n]), self.buf[n:]
        return out

    def line(self, timeout=5):
        dl = time.time() + timeout
        while b"\n" not in self.buf: self._fill(dl)
        i = self.buf.index(b"\n"); out, self.buf = bytes(self.buf[:i]), self.buf[i + 1:]
        return out.decode(errors="replace").strip()

    def cmd(self, s):
        self.s.write((s + "\n").encode())

CH = 32768


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port"); ap.add_argument("capture")
    ap.add_argument("--args", default="2 128 2 0 1 850", help="VFM args after the rate index: D px std pol sel kbps")
    ap.add_argument("--k", type=int, default=0); ap.add_argument("--z", type=int, default=1)
    ap.add_argument("--host", help="demod_host binary for the bit-exact comparison")
    a = ap.parse_args()
    data = open(a.capture, "rb").read()
    n = len(data) // 8192 * 8192
    d = Dev(a.port)
    out = bytearray(); tot = [0] * 13; nl = 0; t0 = time.time()
    for c in range(0, n, CH):
        chunk = data[c:c + CH]; m = len(chunk) // 8192 * 8192
        words = [int.from_bytes(chunk[i:i + 4], "little") for i in range(0, m, 4)]
        pend = 0   # (a few lines in flight: the device's input buffer is small)
        for w0 in range(0, len(words), 12):
            d.cmd("DMLOAD %d %s" % (w0, " ".join("%x" % w for w in words[w0:w0 + 12]))); pend += 1
            while pend >= 4 or (pend and w0 + 12 >= len(words)):
                r = d.line(10); pend -= 1
                if not r.startswith("OK"):
                    sys.exit("DMLOAD: " + r)
        d.cmd("DMP8 %d %d %d %d %s" % (c == 0, m, a.k, a.z, a.args))
        while True:
            r = d.line(20)
            f = r.split()
            if f[0] == "DP8B":
                out += d.read(int(f[2]))
            elif f[0] == "DP8":
                nl += int(f[1])
                for i in range(13):
                    tot[i] += int(f[4 + i])
                break
            else:
                sys.exit("DMP8: " + r)
    nb = n / 8192
    print("device: %d bytes in, %d lines, %d bytes out (%.1f s)" % (n, nl, len(out), time.time() - t0))
    print("cycles/byte: disc %.3f sync %.3f slice %.3f" % (tot[0] / n, tot[1] / n, tot[2] / n))
    L = max(tot[6], 1)
    print("line logic per line: edge %.0f vsync %.0f tip/blank %.0f rest %.0f | loop %.0f, outside the loop %.0f per block (cycles, %d lines)"
          % (tot[3] / L, tot[4] / L, tot[5] / L, (tot[8] - tot[3] - tot[4] - tot[5]) / L, tot[8] / L, (tot[7] - tot[8]) / nb, tot[6]))
    if tot[9]:
        px = int(a.args.split()[1])
        print("per line: slicer %.0f, encoder and the rest %.0f cycles (%.1f / %.1f per pixel), encoder slow paths %.1f, vfz_enc %.0f" % (tot[10] / L, (tot[9] - tot[10]) / L, tot[10] / L / px, (tot[9] - tot[10]) / L / px, tot[11] / L, tot[12] / L))
    if a.host:
        with tempfile.TemporaryDirectory() as td:
            fo = os.path.join(td, "h.bin")
            D, px, st, pol, sel, kb = a.args.split()[:6]
            mode = "vfzb" if a.z else "vfmb"
            subprocess.run([a.host, mode, a.capture, fo, "0", "8192", "0", D, px, st, pol, sel, str(int(kb) * 1000), str(a.k)],
                           check=True, capture_output=True)
            h = open(fo, "rb").read()
            if not a.z:   # host: u32 block index before every record
                rec = 8 + int(px); h = b"".join(h[i + 4:i + 4 + rec] for i in range(0, len(h), 4 + rec))
            print("host: %d bytes, %s" % (len(h), "EQUAL" if h == bytes(out) else "DIFFERENT (first at %d)" %
                  next((i for i in range(min(len(h), len(out))) if h[i] != out[i]), min(len(h), len(out)))))


if __name__ == "__main__":
    main()
