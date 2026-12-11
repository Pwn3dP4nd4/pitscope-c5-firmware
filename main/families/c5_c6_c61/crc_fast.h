/* CRC-32 (zlib / esp_rom_crc32_le(0, ...)) by slicing-by-4 from four 1 KB tables in RAM (heap, built on first use).
 * The ROM routine costs ~9.5 cycles per byte on the C5 (VFZBENCH frame); a VFM frame of ~2.2 KB then takes ~0.4 of a
 * 1.4 ms block of CPU.  Without the tables (no memory) it falls back to the ROM. */
#pragma once
#include <stdint.h>
#include <stdlib.h>
#include "esp_heap_caps.h"
#include "esp_rom_crc.h"

static uint32_t *crcf_t;   /* [4][256] */
static bool crcf_init(void) {
    if (crcf_t) return true;
    uint32_t *t = heap_caps_malloc(4 * 256 * sizeof(uint32_t), MALLOC_CAP_8BIT);
    if (!t) return false;
    for (unsigned i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) c = c & 1 ? (c >> 1) ^ 0xedb88320u : c >> 1;
        t[i] = c;
    }
    for (unsigned i = 0; i < 256; i++)
        for (unsigned k = 1; k < 4; k++) t[k * 256 + i] = (t[(k - 1) * 256 + i] >> 8) ^ t[t[(k - 1) * 256 + i] & 255u];
    crcf_t = t;
    return true;
}
/* crc32_le semantics: crcf(c, p, n) == esp_rom_crc32_le(c, p, n). */
static uint32_t crcf(uint32_t crc, const uint8_t *p, unsigned n) {
    if (!crcf_t && !crcf_init()) return esp_rom_crc32_le(crc, p, n);
    const uint32_t *t0 = crcf_t, *t1 = t0 + 256, *t2 = t0 + 512, *t3 = t0 + 768;
    crc = ~crc;
    for (; n && ((uintptr_t)p & 3u); n--) crc = t0[(crc ^ *p++) & 255u] ^ (crc >> 8);
    const uint32_t *w = (const uint32_t *)p;
    for (; n >= 8; n -= 8, w += 2) {
        uint32_t a = crc ^ w[0], b = w[1];
        a = t3[a & 255u] ^ t2[(a >> 8) & 255u] ^ t1[(a >> 16) & 255u] ^ t0[a >> 24];
        b ^= a;
        crc = t3[b & 255u] ^ t2[(b >> 8) & 255u] ^ t1[(b >> 16) & 255u] ^ t0[b >> 24];
    }
    p = (const uint8_t *)w;
    for (; n; n--) crc = t0[(crc ^ *p++) & 255u] ^ (crc >> 8);
    return ~crc;
}
