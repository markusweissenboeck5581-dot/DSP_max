/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#pragma once
#include <stdint.h>
#include <stdbool.h>

// One DMA word holds 32 half-bit levels in chronological order, LSB first.
// A valid payload changes level at every bit boundary. XOR the halves,
// then compact the even bits to recover 16 payload bits without a bit loop.
static inline uint32_t spdif_pairs(uint32_t x) {
    x = (x ^ (x >> 1)) & 0x55555555u;
    x = (x | (x >> 1)) & 0x33333333u;
    x = (x | (x >> 2)) & 0x0f0f0f0fu;
    x = (x | (x >> 4)) & 0x00ff00ffu;
    return (x | (x >> 8)) & 0xffffu;
}

typedef enum {
    SPDIF_WAIT, SPDIF_READY, SPDIF_RATE, SPDIF_NON_PCM, SPDIF_INVALID,
    SPDIF_PARITY, SPDIF_SYNC, SPDIF_OVERFLOW, SPDIF_UNAVAILABLE
} spdif_status_t;

typedef struct {
    unsigned frame;
    uint8_t status[2];
    bool emphasis;
} spdif_block_t;

static inline bool spdif_pre(uint32_t word, uint8_t code) {
    return (uint8_t)word == code || ((word ^ code) & 255u) == 255u;
}

static inline spdif_status_t spdif_unpack(uint32_t lo, uint32_t hi, uint32_t *data) {
    // Includes the preamble-to-payload boundary and the seam at bit 32.
    if (((lo ^ (lo << 1)) & 0x55555500u) != 0x55555500u ||
        ((hi ^ ((hi << 1) | (lo >> 31))) & 0x55555555u) != 0x55555555u)
        return SPDIF_SYNC;
    uint32_t x = (spdif_pairs(lo) >> 4) | (spdif_pairs(hi) << 12);
    *data = x;
    x ^= x >> 16;
    x ^= x >> 8;
    x ^= x >> 4;
    if ((0x6996u >> (x & 15u)) & 1u) return SPDIF_PARITY;
    return (*data & (1u << 24)) ? SPDIF_INVALID : SPDIF_READY;
}

// B, M and W preambles in wire order, allowing either cable polarity.
// Publish neither channel if either subframe fails.
static inline spdif_status_t spdif_frame(spdif_block_t *s, const uint32_t w[4],
                                         int32_t *l, int32_t *r) {
    if (!spdif_pre(w[0], s->frame ? 0x47 : 0x17) || !spdif_pre(w[2], 0x27) ||
        ((w[1] >> 31) == (w[2] & 1u))) return SPDIF_SYNC;
    uint32_t x[2];
    for (unsigned ch = 0; ch < 2; ++ch) {
        spdif_status_t rc = spdif_unpack(w[ch*2], w[ch*2+1], &x[ch]);
        if (rc != SPDIF_READY) return rc;
    }
    if (s->frame == 1 && ((x[0] | x[1]) & (1u << 26))) return SPDIF_NON_PCM;
    if (s->frame < 8) {
        for (unsigned ch = 0; ch < 2; ++ch) {
            if (!s->frame) s->status[ch] = 0;
            s->status[ch] |= ((x[ch] >> 26) & 1u) << s->frame;
        }
    }
    if (s->frame == 7) s->emphasis = (s->status[0] & 0x39u) == 8u;
    if (++s->frame == 192) s->frame = 0;
    *l = (int32_t)(x[0] << 8);
    *r = (int32_t)(x[1] << 8);
    return SPDIF_READY;
}

static inline uint32_t spdif_rate(uint32_t words, uint32_t us) {
    if (us < 4000u || us > 10000u || words > 2048u) return 0;
    uint32_t hz = (words * 250000u) / us;
    if (hz >= 43659u && hz <= 44541u) return 44100u;
    if (hz >= 47520u && hz <= 48480u) return 48000u;
    return 0;
}
