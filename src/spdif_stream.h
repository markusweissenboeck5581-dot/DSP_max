/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#pragma once
#include "spdif_decode.h"

#define SPDIF_RING_BITS 11u
#define SPDIF_WORDS (1u << (SPDIF_RING_BITS - 2))
#define SPDIF_RELOAD (1u << 27)
#define SPDIF_CAPACITY 4096u

typedef struct {
    uint32_t rd, shift, start_us, start_wr, rate, count, head;
    spdif_block_t block;
    bool aligned, qualified, playing;
    spdif_status_t status;
    uint32_t errors, overruns, underruns;
} spdif_stream_t;

typedef struct { int32_t l, r; } spdif_pcm_t;

static inline void spdif_loss(spdif_stream_t *s, spdif_status_t reason) {
    if (s->aligned || s->playing) ++s->errors;
    if (reason == SPDIF_OVERFLOW) ++s->overruns;
    s->aligned = s->qualified = s->playing = false;
    s->count = 0;
    s->status = reason;
}

// At most one word of search per call. Locate a run of three identical
// levels followed by the opposite level, then check the B preamble.
static inline int spdif_find_b(uint32_t a, uint32_t b) {
    uint32_t diff = a ^ ((a >> 1) | (b << 31));
    uint32_t next = b ^ (b >> 1);
    uint32_t candidates = ~diff & ~((diff >> 1) | (next << 31)) &
                          ((diff >> 2) | (next << 30));
    while (candidates) {
        unsigned n = (unsigned)__builtin_ctz(candidates);
        if (spdif_pre(n ? (a >> n) | (b << (32-n)) : a, 0x17)) return (int)n;
        candidates &= candidates - 1;
    }
    return -1;
}

static inline uint32_t spdif_delta(uint32_t wr, uint32_t rd) {
    return (wr - rd) & (SPDIF_RELOAD - 1u);
}

// Single consumer (TX IRQ). DMA self-reloads after 2^27 words, not
// after each physical lap. A full lap cannot masquerade as an empty ring.
static inline bool spdif_service(spdif_stream_t *s, const volatile uint32_t *raw,
        spdif_pcm_t *pcm, uint32_t wr, uint32_t now, uint32_t fs, uint32_t target,
        int32_t *left, int32_t *right, uint32_t frames) {
    uint32_t avail = spdif_delta(wr, s->rd);
    // Even silence has BMC transitions. Two constant words mean loss of carrier.
    if (avail >= 2 && avail < SPDIF_WORDS) {
        uint32_t last = raw[(wr-1) & (SPDIF_WORDS-1)];
        if ((last == 0 || last == UINT32_MAX) && raw[(wr-2) & (SPDIF_WORDS-1)] == last) {
            spdif_loss(s, SPDIF_WAIT);
            s->rd = s->start_wr = wr;
            s->start_us = now;
            s->rate = 0;
            return false;
        }
    }
    if (avail > SPDIF_WORDS - 32u) {
        spdif_loss(s, SPDIF_OVERFLOW);
        s->rd = s->start_wr = wr;
        s->start_us = now;
        s->rate = 0;
        return false;
    }
    uint32_t elapsed = now - s->start_us;
    if (elapsed >= 8000u) {
        uint32_t rate = spdif_rate(spdif_delta(wr, s->start_wr), elapsed);
        s->start_us = now;
        s->start_wr = wr;
        if (s->rate != rate || !rate) {
            spdif_loss(s, rate ? SPDIF_WAIT : SPDIF_RATE);
            s->rd = wr;
            s->rate = rate;
            return false;
        }
    }
    if (!s->rate) {
        s->rd = wr;
        return false;
    }
    const uint32_t mask = SPDIF_WORDS - 1;
    // Allow for a running 44.1 kHz output during acquisition of 48 kHz.
    unsigned budget = frames * 4 + 8;
    while (avail >= 5 && budget >= 4) {
        if (!s->aligned) {
            int n = spdif_find_b(raw[s->rd & mask], raw[(s->rd+1) & mask]);
            if (n < 0) {
                ++s->rd;
                --avail;
                --budget;
                continue;
            }
            s->shift = (unsigned)n;
            s->block = (spdif_block_t){0};
            s->aligned = true;
        }
        uint32_t w[4];
        for (unsigned i = 0; i < 4; ++i) {
            uint32_t j = s->rd + i;
            w[i] = raw[j & mask] >> s->shift;
            if (s->shift) w[i] |= raw[(j+1) & mask] << (32-s->shift);
        }
        s->rd += 4;
        avail -= 4;
        budget -= 4;
        spdif_pcm_t pair;
        spdif_status_t rc = spdif_frame(&s->block, w, &pair.l, &pair.r);
        if (rc != SPDIF_READY) {
            spdif_loss(s, rc);
            return false;
        }
        if (s->block.frame == 8) s->qualified = true;
        if (s->rate != fs) {
            s->status = SPDIF_RATE;
            continue;
        }
        if (s->count == SPDIF_CAPACITY) {
            spdif_loss(s, SPDIF_OVERFLOW);
            return false;
        }
        pcm[(s->head + s->count++) & (SPDIF_CAPACITY-1)] = pair;
    }
    if (!s->qualified || s->rate != fs || (!s->playing && s->count < target + frames))
        return false;
    if (s->count < frames) {
        ++s->underruns;
        spdif_loss(s, SPDIF_WAIT);
        return false;
    }
    s->playing = true;
    s->status = SPDIF_READY;
    for (unsigned i = 0; i < frames; ++i) {
        spdif_pcm_t pair = pcm[s->head++ & (SPDIF_CAPACITY-1)];
        left[i] = pair.l;
        right[i] = pair.r;
    }
    s->count -= frames;
    return true;
}
