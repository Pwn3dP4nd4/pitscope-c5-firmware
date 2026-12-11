# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ESPsoup contributors
"""Decoder for the compressed VFM line records (VFMZ, `VFZ` frames), see vfz_enc in
main/families/c5_c6_c61/demod_dsp.h and docs/espsoup-c5.md.

    VFZ <seq> <t_us> <nlines> <px> <gap_in> <sum> <tip_khz> <blank_khz> <st> <bytes>   + bytes
    sum: frame_sum(bytes) (32-bit word sums, cheaper on the device than the CRC-32 of VFL frames)
    record: u16 line, u8 flags, u8 field_count, u16 t16 (low 16 bits), u8 len, len bytes (u8 q, u8 k, bit stream LSB first: 8-bit first pixel, codes)

decode_records(payload, n, px) -> list of (line, flags, field_count, t16_low16, pixels: bytes)
A small C decoder is compiled once into tools/__pycache__ (cc) and used through ctypes; without a C compiler the
pure-Python decoder is used (about 1/100 of the speed: fine for files, too slow for live px 128 at full line rate).
"""
import ctypes, os, subprocess, tempfile

REC = 7
ESC = 20
M32 = 0xffffffff


def frame_sum(data):
    """Check of a VFZ payload (vfz_sum in demod_dsp.h): little-endian 32-bit words, the last one zero-padded;
    a = sum, b = sum of the running a (mod 2^32); a ^ (b rotated by 16)."""
    data = bytes(data)
    if len(data) & 3:
        data += bytes(4 - (len(data) & 3))
    w = memoryview(data).cast("I") if __import__("sys").byteorder == "little" else [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data), 4)]
    n = len(w)
    a = sum(w) & M32
    b = sum(x * (n - i) for i, x in enumerate(w)) & M32
    return a ^ (((b << 16) | (b >> 16)) & M32)

_C = r"""
#include <stdint.h>
int vfz_dec_frame(const uint8_t *b, int nb, int n, int px, uint8_t *pix, uint8_t *hdr) {
    int off = 0;
    for (int l = 0; l < n; l++) {
        if (off + 7 > nb) return -1;
        const uint8_t *r = b + off; int len = r[6];
        for (int j = 0; j < 6; j++) hdr[l * 6 + j] = r[j];
        if (off + 7 + len > nb || len < 3 || !r[7] || r[8] > 9) return -1;
        const uint8_t *o = r + 7; unsigned q = o[0], k = o[1], nbits = (unsigned)(len - 2) * 8, pos = 8;
        uint8_t *x = pix + (long)l * px; int p = o[2]; x[0] = (uint8_t)p;
#define BIT() (pos < nbits ? (o[2 + (pos >> 3)] >> (pos & 7)) & 1u : 2u)
        for (int i = 1; i < px; i++) {
            unsigned qu = 0, u = 0, bt;
            while (qu < 20 && (bt = BIT()) == 1u) { qu++; pos++; }
            if (qu < 20) { if (BIT() != 0u) return -1; pos++; u = qu << k;
                for (unsigned j = 0; j < k; j++) { bt = BIT(); if (bt > 1u) return -1; u |= bt << j; pos++; } }
            else for (int j = 0; j < 10; j++) { bt = BIT(); if (bt > 1u) return -1; u |= bt << j; pos++; }
            unsigned rr = (u + 1) >> 1; p += (u & 1u) ? -(int)(rr * q) : (int)(rr * q);
            x[i] = (uint8_t)(p < 0 ? 0 : p > 255 ? 255 : p);
        }
        off += 7 + len;
    }
    return off;
}
"""
_lib = None


def _load():
    global _lib
    if _lib is not None: return _lib or None
    _lib = False
    d = os.path.join(os.path.dirname(os.path.abspath(__file__)), "__pycache__")
    so = os.path.join(d, "vfz_dec.so")
    try:
        if not os.path.exists(so) or os.path.getmtime(so) < os.path.getmtime(__file__):
            os.makedirs(d, exist_ok=True)
            with tempfile.NamedTemporaryFile("w", suffix=".c", delete=False) as f: f.write(_C); src = f.name
            subprocess.run(["cc", "-O2", "-shared", "-fPIC", "-o", so, src], check=True, capture_output=True)
            os.unlink(src)
        lib = ctypes.CDLL(so)
        lib.vfz_dec_frame.restype = ctypes.c_int
        _lib = lib
    except (OSError, subprocess.CalledProcessError):
        _lib = False
    return _lib or None


def _dec_py(o, px):
    q, k, p = o[0], o[1], o[2]
    if not q or k > 9: raise ValueError("bad record header")
    nbits, pos, out = (len(o) - 2) * 8, 8, bytearray([p])
    def bit():
        if pos >= nbits: raise ValueError("record too short")
        return (o[2 + (pos >> 3)] >> (pos & 7)) & 1
    for _ in range(1, px):
        qu = 0
        while qu < ESC and bit(): qu += 1; pos += 1
        if qu < ESC:
            pos += 1; u = qu << k
            for j in range(k): u |= bit() << j; pos += 1
        else:
            u = 0
            for j in range(10): u |= bit() << j; pos += 1
        r = (u + 1) >> 1; p += -r * q if u & 1 else r * q
        out.append(0 if p < 0 else 255 if p > 255 else p)
    return bytes(out)


def decode_records(payload, n, px, pure=False):
    lib = None if pure else _load()
    if lib:
        pix = ctypes.create_string_buffer(n * px); hdr = ctypes.create_string_buffer(n * 6)
        r = lib.vfz_dec_frame(bytes(payload), len(payload), n, px, pix, hdr)
        if r < 0: raise ValueError("bad VFZ payload")
        P, H = pix.raw, hdr.raw
        return [(H[6*l] | H[6*l+1] << 8, H[6*l+2], H[6*l+3], H[6*l+4] | H[6*l+5] << 8, P[l*px:(l+1)*px]) for l in range(n)]
    out, off = [], 0
    for _ in range(n):
        r = payload[off:off + REC]; ln = r[6]
        out.append((r[0] | r[1] << 8, r[2], r[3], r[4] | r[5] << 8, _dec_py(payload[off + REC:off + REC + ln], px)))
        off += REC + ln
    return out


def split_records(payload):
    """Record boundaries without decoding (sizes, statistics)."""
    off, sizes = 0, []
    while off + REC <= len(payload):
        ln = payload[off + 6]; sizes.append(REC + ln); off += REC + ln
    return sizes


if __name__ == "__main__":   # self-test: python tools/vfz.py <records.bin> <px> <decoded.bin>  (demod_host vfz* with VFZ_DEC)
    import sys
    data = open(sys.argv[1], "rb").read(); px = int(sys.argv[2]); ref = open(sys.argv[3], "rb").read()
    n = len(split_records(data))
    for pure in (False, True):
        recs = decode_records(data, n, px, pure=pure)
        dec = b"".join(r[4] for r in recs)
        print(f"{'python' if pure else 'ctypes C'}: {n} records, decoded {'identical' if dec == ref else 'DIFFERENT'} to demod_host")
