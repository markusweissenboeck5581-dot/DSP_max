/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_DAC_PACK_H
#define DSPMAX_DAC_PACK_H

#include "pico.h"
#include "dspmax_config.h"

static uint32_t dac_mode_tx_block_words(dspmax_dac_mode_t mode, uint32_t osr_samples) {
    uint32_t bits_per_sample;
    switch (mode) {
        case DSPMAX_DAC_I2S_32_BAL:      bits_per_sample = 128u; break;
        case DSPMAX_DAC_I2S_16_BAL:
        case DSPMAX_DAC_I2S_32:          bits_per_sample = 64u;  break;
        case DSPMAX_DAC_BURRBROWN_24:
        case DSPMAX_DAC_BURRBROWN_24_BAL:bits_per_sample = 48u;  break;
        case DSPMAX_DAC_BURRBROWN_20:
        case DSPMAX_DAC_BURRBROWN_20_BAL:bits_per_sample = 40u;  break;
        case DSPMAX_DAC_BURRBROWN_18:
        case DSPMAX_DAC_BURRBROWN_18_BAL:bits_per_sample = 36u;  break;
        case DSPMAX_DAC_TDA1540:
        case DSPMAX_DAC_TDA1540_BAL:     bits_per_sample = 28u;  break;
        default:                         bits_per_sample = 32u;  break;
    }
    return (osr_samples * bits_per_sample) / 32u;
}

/* ============================================================================
 * Schnelles Morton-Bit-Interleaving & MSB-first Bitstream-Packer (im RAM)
 * ============================================================================ */
/* 512 bytes SRAM. Build once before DMA starts, never fetch from XIP. */
static uint16_t g_spread8[256];

static void dac_pack_init(void) {
    for (uint32_t i = 0; i < 256u; ++i) {
        uint32_t x = i;
        x = (x | (x << 4)) & 0x0F0Fu;
        x = (x | (x << 2)) & 0x3333u;
        g_spread8[i] = (uint16_t)((x | (x << 1)) & 0x5555u);
    }
}

static inline uint32_t __not_in_flash_func(spread16)(uint32_t x) {
    return g_spread8[x & 255u] | ((uint32_t)g_spread8[(x >> 8) & 255u] << 16);
}

static inline uint32_t __not_in_flash_func(bb20_high)(uint32_t l, uint32_t r) {
    return spread16(l >> 8) | (spread16(r >> 8) << 1);
}

static inline uint32_t __not_in_flash_func(bb20_low)(uint32_t l, uint32_t r) {
    return g_spread8[(l >> 4) & 15u] | ((uint32_t)g_spread8[(r >> 4) & 15u] << 1);
}

typedef struct {
    uint32_t *out;
    uint32_t  idx;
    uint64_t  acc;
    uint32_t  bits;
} bitwriter_t;

static inline void __not_in_flash_func(bw_push)(bitwriter_t *bw, uint32_t val, uint32_t nbits) {
    bw->acc   = (bw->acc << nbits) | ((uint64_t)val & ((1ULL << nbits) - 1ULL));
    bw->bits += nbits;
    if (bw->bits >= 32u) {
        bw->bits -= 32u;
        bw->out[bw->idx++] = (uint32_t)(bw->acc >> bw->bits);
    }
}

static void __not_in_flash_func(pack_osr_block_for_dac)(
    dspmax_dac_mode_t mode,
    uint32_t osr_samples,
    const int32_t *l_samples,
    const int32_t *r_samples,
    uint32_t *block)
{
    switch (mode) {
        case DSPMAX_DAC_I2S_16: {
            /* Standard Philips I2S Stereo (32 BCK/Frame): 16b L | 16b R */
            for (uint32_t s = 0; s < osr_samples; ++s) {
                const uint32_t ul = ((uint32_t)l_samples[s] >> 8) & 0xFFFFu;
                const uint32_t ur = ((uint32_t)r_samples[s] >> 8) & 0xFFFFu;
                block[s] = (ul << 16) | ur;
            }
            break;
        }

        case DSPMAX_DAC_I2S_16_BAL: {
            /* Dual-Mono Balanced I2S (32 BCK/Frame): Wort 0 = Morton(+L,+R), Wort 1 = Morton(!L,!R) */
            for (uint32_t s = 0; s < osr_samples; ++s) {
                const uint32_t ul = ((uint32_t)l_samples[s] >> 8) & 0xFFFFu;
                const uint32_t ur = ((uint32_t)r_samples[s] >> 8) & 0xFFFFu;
                const uint32_t w0 = spread16(ul) | (spread16(ur) << 1);
                block[2u * s]      = w0;
                block[2u * s + 1u] = ~w0;
            }
            break;
        }

        case DSPMAX_DAC_I2S_32: {
            /* Standard Philips I2S Stereo (64 BCK/Frame): 24b linksbuendig im 32b-Slot */
            for (uint32_t s = 0; s < osr_samples; ++s) {
                block[2u * s]      = (uint32_t)l_samples[s] << 8;
                block[2u * s + 1u] = (uint32_t)r_samples[s] << 8;
            }
            break;
        }

        case DSPMAX_DAC_I2S_32_BAL: {
            /* Dual-Mono Balanced I2S (64 BCK/Frame): +L/+R (2 Worte) dann -L/-R (2 Worte) */
            for (uint32_t s = 0; s < osr_samples; ++s) {
                const int32_t  ls = l_samples[s];
                const int32_t  rs = r_samples[s];
                const int32_t  nl = (ls <= -8388608) ? 8388607 : -ls;
                const int32_t  nr = (rs <= -8388608) ? 8388607 : -rs;
                const uint32_t ul = (uint32_t)ls << 8;
                const uint32_t ur = (uint32_t)rs << 8;
                const uint32_t unl = (uint32_t)nl << 8;
                const uint32_t unr = (uint32_t)nr << 8;
                block[4u * s]      = spread16(ul >> 16)  | (spread16(ur >> 16)  << 1);
                block[4u * s + 1u] = spread16(ul & 0xFFFFu) | (spread16(ur & 0xFFFFu) << 1);
                block[4u * s + 2u] = spread16(unl >> 16) | (spread16(unr >> 16) << 1);
                block[4u * s + 3u] = spread16(unl & 0xFFFFu) | (spread16(unr & 0xFFFFu) << 1);
            }
            break;
        }

        case DSPMAX_DAC_BURRBROWN_24:
        case DSPMAX_DAC_BURRBROWN_24_BAL: {
            uint32_t w = 0u;
            for (uint32_t s = 0; s < osr_samples; s += 2u) {
                const uint32_t ul0 = (uint32_t)l_samples[s]      & 0x00FFFFFFu;
                const uint32_t ur0 = (uint32_t)r_samples[s]      & 0x00FFFFFFu;
                const uint32_t ul1 = (uint32_t)l_samples[s + 1u] & 0x00FFFFFFu;
                const uint32_t ur1 = (uint32_t)r_samples[s + 1u] & 0x00FFFFFFu;

                const uint32_t s0_hi = spread16(ul0 >> 8)    | (spread16(ur0 >> 8)    << 1);
                const uint32_t s0_lo = (uint32_t)g_spread8[ul0 & 0xFFu] | ((uint32_t)g_spread8[ur0 & 0xFFu] << 1);
                const uint32_t s1_hi = spread16(ul1 >> 8)    | (spread16(ur1 >> 8)    << 1);
                const uint32_t s1_lo = (uint32_t)g_spread8[ul1 & 0xFFu] | ((uint32_t)g_spread8[ur1 & 0xFFu] << 1);

                block[w++] = s0_hi;
                block[w++] = (s0_lo << 16) | (s1_hi >> 16);
                block[w++] = (s1_hi << 16) | s1_lo;
            }
            break;
        }

        case DSPMAX_DAC_BURRBROWN_20:
        case DSPMAX_DAC_BURRBROWN_20_BAL: {
            // Four 40-bit frames form exactly five DMA words. Every
            // supported block contains a multiple of eight frames.
            for (uint32_t s = 0; s < osr_samples; s += 4u) {
                const int32_t *l = l_samples + s, *r = r_samples + s;
                const uint32_t a = bb20_high(l[0], r[0]);
                const uint32_t b = bb20_high(l[1], r[1]);
                const uint32_t c = bb20_high(l[2], r[2]);
                const uint32_t d = bb20_high(l[3], r[3]);
                *block++ = a;
                *block++ = (bb20_low(l[0], r[0]) << 24) | (b >> 8);
                *block++ = (b << 24) | (bb20_low(l[1], r[1]) << 16) | (c >> 16);
                *block++ = (c << 16) | (bb20_low(l[2], r[2]) << 8) | (d >> 24);
                *block++ = (d << 8) | bb20_low(l[3], r[3]);
            }
            break;
        }

        case DSPMAX_DAC_BURRBROWN_18:
        case DSPMAX_DAC_BURRBROWN_18_BAL: {
            bitwriter_t bw = { .out = block, .idx = 0u, .acc = 0ULL, .bits = 0u };
            for (uint32_t s = 0; s < osr_samples; ++s) {
                const uint32_t ul  = (uint32_t)l_samples[s] & 0x00FFFFFFu;
                const uint32_t ur  = (uint32_t)r_samples[s] & 0x00FFFFFFu;
                const uint32_t hi  = spread16(ul >> 8) | (spread16(ur >> 8) << 1);
                const uint32_t lo4 = (uint32_t)g_spread8[(ul >> 6) & 0x3u] | ((uint32_t)g_spread8[(ur >> 6) & 0x3u] << 1);
                bw_push(&bw, hi,  32u);
                bw_push(&bw, lo4, 4u);
            }
            break;
        }

        case DSPMAX_DAC_BURRBROWN_16:
        case DSPMAX_DAC_BURRBROWN_16_BAL:
        case DSPMAX_DAC_TDA1541_STAG: {
            for (uint32_t s = 0; s < osr_samples; ++s) {
                const uint32_t ul = ((uint32_t)l_samples[s] >> 8) & 0xFFFFu;
                const uint32_t ur = ((uint32_t)r_samples[s] >> 8) & 0xFFFFu;
                block[s] = spread16(ul) | (spread16(ur) << 1);
            }
            break;
        }

        case DSPMAX_DAC_TDA1541_SIM:
        case DSPMAX_DAC_TDA1541_SIM_BAL: {
            /* TDA1541 Simultaneous / Balanced: 16-Bit OFFSET BINARY (MSB invertiert!).
             * GP18/19 invertieren die identische zweite DMA-Spur im BAL-Modus. */
            for (uint32_t s = 0; s < osr_samples; ++s) {
                const uint32_t ul = (((uint32_t)l_samples[s] >> 8) & 0xFFFFu) ^ 0x8000u;
                const uint32_t ur = (((uint32_t)r_samples[s] >> 8) & 0xFFFFu) ^ 0x8000u;
                block[s] = spread16(ul) | (spread16(ur) << 1);
            }
            break;
        }

        case DSPMAX_DAC_TDA1540:
        case DSPMAX_DAC_TDA1540_BAL: {
            /* TDA1540: 14-Bit OFFSET BINARY (MSB invertiert -> Bit 13!), 28 Bit / Sample */
            bitwriter_t bw = { .out = block, .idx = 0u, .acc = 0ULL, .bits = 0u };
            for (uint32_t s = 0; s < osr_samples; ++s) {
                const uint32_t ul = (((uint32_t)l_samples[s] >> 10) & 0x3FFFu) ^ 0x2000u;
                const uint32_t ur = (((uint32_t)r_samples[s] >> 10) & 0x3FFFu) ^ 0x2000u;
                const uint32_t w28 = spread16(ul) | (spread16(ur) << 1);
                bw_push(&bw, w28, 28u);
            }
            break;
        }
    }
}

/* Volatile destination prevents GCC from calling flash-resident memcpy
 * in the DMA interrupt. Only the configured DMA words may be touched. */
static inline void __not_in_flash_func(dac_copy_silence)(
    volatile uint32_t *dst, const uint32_t *silence, uint32_t words) {
    for (uint32_t i = 0; i < words; ++i) {
        dst[i] = silence[i];
    }
}

#endif
