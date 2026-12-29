/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "dac_pack.h"

/* Independent serial reference for all 17 DAC modes. */
static void check(dspmax_dac_mode_t mode, unsigned n, const int32_t *l, const int32_t *r) {
    static const unsigned widths[DSPMAX_DAC_MODE_COUNT] = {
        16, 16, 32, 32,
        24, 24, 20, 20, 18, 18, 16, 16,
        16, 16, 16, 14, 14
    };
    unsigned width = widths[mode];
    uint32_t expected[4*DSPMAX_MAX_OSR_SAMPLES+2] = {0}, actual[4*DSPMAX_MAX_OSR_SAMPLES+2];
    unsigned bit = 0;

    if (mode == DSPMAX_DAC_I2S_16) {
        for (unsigned s = 0; s < n; ++s) {
            expected[s] = ((((uint32_t)l[s] >> 8) & 0xFFFFu) << 16) |
                          (((uint32_t)r[s] >> 8) & 0xFFFFu);
        }
        bit = n * 32u;
    } else if (mode == DSPMAX_DAC_I2S_32) {
        for (unsigned s = 0; s < n; ++s) {
            expected[2u * s]      = (uint32_t)l[s] << 8;
            expected[2u * s + 1u] = (uint32_t)r[s] << 8;
        }
        bit = n * 64u;
    } else if (mode == DSPMAX_DAC_I2S_32_BAL) {
        for (unsigned s = 0; s < n; ++s) {
            const int32_t nl = (l[s] <= -8388608) ? 8388607 : -l[s];
            const int32_t nr = (r[s] <= -8388608) ? 8388607 : -r[s];
            const uint32_t vals[2][2] = {
                { (uint32_t)r[s] << 8, (uint32_t)l[s] << 8 },
                { (uint32_t)nr   << 8, (uint32_t)nl   << 8 }
            };
            for (unsigned phase = 0; phase < 2; ++phase) {
                for (unsigned j = 0; j < 32u; ++j) {
                    for (unsigned ch = 0; ch < 2; ++ch) {
                        uint32_t v = (vals[phase][ch] >> (31u - j)) & 1u;
                        expected[bit / 32u] |= v << (31u - bit % 32u);
                        ++bit;
                    }
                }
            }
        }
    } else {
        unsigned copies = (mode == DSPMAX_DAC_I2S_16_BAL) ? 2u : 1u;
        bool offset = mode == DSPMAX_DAC_TDA1541_SIM || mode == DSPMAX_DAC_TDA1541_SIM_BAL ||
                      mode == DSPMAX_DAC_TDA1540 || mode == DSPMAX_DAC_TDA1540_BAL;
        for (unsigned s = 0; s < n; ++s) {
            for (unsigned inv = 0; inv < copies; ++inv) {
                for (unsigned j = 0; j < width; ++j) {
                    for (unsigned ch = 0; ch < 2; ++ch) {
                        uint32_t sample = (uint32_t)(ch ? l[s] : r[s]);
                        uint32_t v = ((sample >> (23u - j)) & 1u) ^ inv ^ (offset && j == 0);
                        expected[bit / 32u] |= v << (31u - bit % 32u);
                        ++bit;
                    }
                }
            }
        }
    }
    unsigned words = bit / 32u;
    assert(words == dac_mode_tx_block_words(mode, n));
    memset(actual, 0xA5, sizeof(actual));
    pack_osr_block_for_dac(mode, n, l, r, actual + 1);
    assert(actual[0] == 0xA5A5A5A5u && actual[words + 1] == 0xA5A5A5A5u);
    assert(memcmp(expected, actual + 1, words * sizeof(uint32_t)) == 0);
    uint32_t copy[4*DSPMAX_MAX_OSR_SAMPLES+2] = {0};
    copy[0] = copy[words + 1] = 0x12345678u;
    dac_copy_silence(copy + 1, actual + 1, words);
    assert(copy[0] == 0x12345678u && copy[words + 1] == 0x12345678u);
    assert(memcmp(expected, copy + 1, words * sizeof(uint32_t)) == 0);
}

int main(void) {
    int32_t l[DSPMAX_MAX_OSR_SAMPLES] = {0}, r[DSPMAX_MAX_OSR_SAMPLES] = {0};
    uint32_t seed = 42;
    dac_pack_init();
    for (unsigned pass = 0; pass <= 256; ++pass) {
        for (unsigned mode = 0; mode < DSPMAX_DAC_MODE_COUNT; ++mode)
            for (unsigned n = 8; n <= DSPMAX_MAX_OSR_SAMPLES; n *= 2)
                check((dspmax_dac_mode_t)mode, n, l, r);
        for (unsigned i = 0; i < DSPMAX_MAX_OSR_SAMPLES; ++i) {
            seed = seed * 1664525u + 1013904223u;
            l[i] = (int32_t)seed;
            seed = seed * 1664525u + 1013904223u;
            r[i] = (int32_t)seed;
        }
    }
    puts("PASS: 26214 DAC blocks (17 modes) including I2S 32f/64f, BAL and offset binary");
    return 0;
}
