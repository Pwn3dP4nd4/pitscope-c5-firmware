# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ESPsoup contributors
"""Run the BitScrambler feasibility probe (firmware built with -DC5_BS_PROBE=ON, never packaged).

python tools/bs_probe.py /dev/ttyACM0 [--freq 2436] [--gain 50] [--seconds 10]

BSBENCH: memory -> memory throughput of both BitScrambler programs (8 KB blocks) and output check.
BSLIVE:  the PARLIO ring at 40 MB/s (as VFM) and every 8 KB block through the BitScrambler, without and with a
         CPU load task; overruns/lost bytes show whether the BitScrambler keeps up, load_frac the CPU share left.
"""
import argparse, sys, time
import serial


def ask(s, cmd, end=None, timeout=5.0):
    s.reset_input_buffer()
    s.write((cmd + "\n").encode())
    out, t0, buf = [], time.time(), b""
    while time.time() - t0 < timeout:
        buf += s.read(s.in_waiting or 1)
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            line = line.decode(errors="replace").strip()
            if line:
                out.append(line); print("  " + line, flush=True)
            if end is None or line.startswith(end):
                return out
    print("  (timeout)", flush=True)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port"); ap.add_argument("--freq", type=int); ap.add_argument("--gain", type=int, default=50)
    ap.add_argument("--seconds", type=int, default=10)
    a = ap.parse_args()
    s = serial.Serial(a.port, 115200, timeout=0.2)
    time.sleep(0.5)
    ask(s, "FWOPT?")
    if a.freq:
        ask(s, f"FREQ {a.freq}")
    ask(s, f"GAIN MANUAL {a.gain}")
    print("BSBENCH (memory -> memory): BSB prog bytes burst b MB/s us/call bytes_out checked bad first_bad lut_order")
    for burst in (0, 32):
        ask(s, f"BSBENCH 500 {burst}", end="BSB lut2", timeout=30)
    print("BSLIVE: END BSLIVE blocks lost overruns late duty bs_MBps call_us_avg call_us_max spin_frac load_frac checked bad")
    for burst in (0, 32):
        for prog in (0, 1):
            for load in (0, 1):
                ask(s, f"BSLIVE {prog} {a.seconds} {load} {burst}", end="END BSLIVE", timeout=a.seconds + 15)
    ask(s, "HEAP?")


if __name__ == "__main__":
    sys.exit(main())
