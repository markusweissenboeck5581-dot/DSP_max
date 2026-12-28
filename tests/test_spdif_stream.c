/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "spdif_stream.h"

static uint32_t raw[SPDIF_WORDS], pos, level;
static spdif_pcm_t pcm[SPDIF_CAPACITY];

static void bit(unsigned b) {
    level = b;
    uint32_t *p = &raw[(pos >> 5) & (SPDIF_WORDS-1)];
    uint32_t mask = 1u << (pos++ & 31);
    *p = (*p & ~mask) | (b ? mask : 0);
}

static void sub(unsigned pre, unsigned data, unsigned parity_error) {
    unsigned invert = level;
    for (unsigned i=0; i<8; ++i) bit(invert ^ ((pre >> i) & 1u));
    unsigned parity = parity_error;
    for (unsigned i=0; i<28; ++i) {
        unsigned b = i == 27 ? parity : (data >> i) & 1u;
        parity ^= b;
        bit(level ^ 1);
        bit(level ^ b);
    }
}

static void run(unsigned fs, unsigned shift, unsigned invert, unsigned frames, unsigned target) {
    memset(raw, 0, sizeof(raw));
    level = invert;
    pos = shift;
    spdif_stream_t s = {0};
    unsigned consumed = 0;
    int32_t l[8], r[8];
    for (unsigned i=0; i<3400; i+=frames) {
        for (unsigned f=i; f<i+frames; ++f) {
            unsigned c = (f % 192 == 3) ? (1u << 26) : 0;
            sub(f%192 ? 0x47 : 0x17, f | c, 0);
            sub(0x27, (0xffffffu-f) | c, 0);
        }
        unsigned us = (unsigned)(((uint64_t)i+frames)*1000000u/fs);
        if (spdif_service(&s, raw, pcm, pos/32, us, fs, target, l, r, frames)) {
            assert(s.rate == fs && s.qualified && s.block.emphasis);
            if (!consumed) {
                assert(s.count >= target);
                consumed = (uint32_t)l[0] >> 8;
                assert(consumed && !(consumed%192));
            }
            for (unsigned j=0; j<frames; ++j, ++consumed) {
                assert((uint32_t)l[j] == consumed*256u);
                assert((uint32_t)r[j] == (0xffffffu-consumed)*256u);
            }
        }
    }
    assert(consumed && s.playing && !s.errors);
    memset(raw, 0, sizeof(raw));
    assert(!spdif_service(&s, raw, pcm, pos/32+4, 85000, fs, target, l, r, frames));
    assert(!s.playing && !s.count && !s.qualified);
    assert(!spdif_service(&s, raw, pcm, s.rd+SPDIF_WORDS, 85100, fs, target, l, r, frames));
    assert(s.overruns == 1 && s.status == SPDIF_OVERFLOW);
}

int main(void) {
    for (unsigned i=0; i<32; ++i) {
        run(44100, i, 0, 2, 64);
        run(48000, i, 1, 8, 64);
    }
    run(48000, 13, 1, 4, 2048);
    assert(spdif_delta(3, SPDIF_RELOAD-7) == 10);
    unsigned reject[] = {32000, 46000, 88200, 96000, 176400, 192000};
    for (unsigned i=0; i<sizeof(reject)/sizeof(*reject); ++i)
        assert(!spdif_rate(reject[i]*32/1000, 8000));

    int32_t l=0, r=0;
    spdif_block_t block = {0};
    pos = level = 0;
    sub(0x17, 0x800000, 0); sub(0x27, 0x7fffff, 0);
    assert(spdif_frame(&block, raw, &l, &r) == SPDIF_READY);
    assert(l == INT32_MIN && r == 0x7fffff00);
    sub(0x47, 1u<<26, 0); sub(0x27, 0, 0);
    assert(spdif_frame(&block, raw+4, &l, &r) == SPDIF_NON_PCM);
    pos = 0;
    sub(0x47, 0, 0); sub(0x27, 1, 1);
    assert(spdif_frame(&block, raw, &l, &r) == SPDIF_PARITY);
    pos = 0;
    sub(0x47, 1u<<24, 0); sub(0x27, 0, 0);
    assert(spdif_frame(&block, raw, &l, &r) == SPDIF_INVALID);
    raw[0] ^= 1;
    assert(spdif_frame(&block, raw, &l, &r) == SPDIF_SYNC);
    assert(l == INT32_MIN && r == 0x7fffff00);
    puts("PASS: packed S/PDIF stereo, both polarities, 32 offsets, FIFO, rate and errors");
}
