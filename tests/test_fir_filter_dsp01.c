/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax DSP-01 - Reproducible Host UBSan & Fixed-Point Verification Suite
 *
 * Compile & run on any host with GCC or Clang (Linux / WSL / MSYS2):
 *   gcc   -std=c11 -O2 -Wall -Wextra -Werror -fsanitize=undefined -fno-sanitize-recover=all \
 *         -Itests/stubs -Isrc tests/test_fir_filter_dsp01.c -lm -o build_dsp01_ubsan && ./build_dsp01_ubsan
 *   clang -std=c11 -O2 -Wall -Wextra -Werror -fsanitize=undefined -fno-sanitize-recover=all \
 *         -Itests/stubs -Isrc tests/test_fir_filter_dsp01.c -lm -o build_dsp01_ubsan && ./build_dsp01_ubsan
 * ============================================================================ */

#include <assert.h>
#include <inttypes.h>
#include <limits.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Include production implementation directly so both public API and static
 * Q2.30 coefficient arrays are exercised under UBSan without altering src/. */
#define DSPMAX_TEST_LEGACY_FIR 1
#include "fir_filter.c"

/* ----------------------------------------------------------------------------
 * Independent Fixed-Point Reference (explicit 128-bit / double checks)
 * ---------------------------------------------------------------------------- */
static int64_t ref_floor_div_pow2(int64_t num, uint32_t shift) {
    const int64_t divisor = INT64_C(1) << shift;
    if (num >= 0) {
        return num / divisor;
    }
    /* Floor toward -infinity for negative values without relying on >> */
    return -(((-num) + divisor - 1) / divisor);
}

static int32_t ref_q59_to_q29(int64_t acc) {
    int64_t r = ref_floor_div_pow2(acc + (INT64_C(1) << 29), 30u);
    if (r >  2147483647LL) r =  2147483647LL;
    if (r < -2147483647LL) r = -2147483647LL;
    return (int32_t)r;
}

typedef struct {
    int32_t  s1[2u * FIR_S1_HIST];
    uint32_t s1_pos;
    int32_t  s2[2u * FIR_S2_HIST];
    uint32_t s2_pos;
    int32_t  s3[2u * FIR_S3_HIST];
    uint32_t s3_pos;
    uint32_t prng_state;
    int32_t  dither_prev;
    int64_t  ns_err1_q32;
    int64_t  ns_err2_q32;
    int32_t  vol_gain_q31;
} ref_ch_t;

static void ref_hb(const int32_t *buf, uint32_t pos, const int32_t *e,
                   uint32_t len, uint32_t center, int32_t *y0, int32_t *y1) {
    const int32_t *x    = &buf[pos];
    const uint32_t half = len >> 1;
    int64_t acc = 0;
    for (uint32_t i = 0u; i < half; ++i) {
        acc += (int64_t)e[i] * (int64_t)x[i];
        acc += (int64_t)e[i] * (int64_t)x[len - 1u - i];
    }
    *y0 = ref_q59_to_q29(acc);
    *y1 = x[center];
}

static void ref_sym_poly2(const int32_t *buf, uint32_t pos,
                          const int32_t *e0, const int32_t *e1, uint32_t len,
                          int32_t *y0, int32_t *y1) {
    const int32_t *x     = &buf[pos];
    const uint32_t half0 = len >> 1;
    const uint32_t len1  = len - 1u;
    const uint32_t half1 = len1 >> 1;
    int64_t a0 = 0;
    for (uint32_t i = 0u; i < half0; ++i) {
        a0 += (int64_t)e0[i] * ((int64_t)x[i] + (int64_t)x[len - 1u - i]);
    }
    int64_t a1 = (int64_t)e1[half1] * (int64_t)x[half1];
    for (uint32_t i = 0u; i < half1; ++i) {
        a1 += (int64_t)e1[i] * ((int64_t)x[i] + (int64_t)x[len1 - 1u - i]);
    }
    *y0 = ref_q59_to_q29(a0);
    *y1 = ref_q59_to_q29(a1);
}

static void ref_poly2(const int32_t *buf, uint32_t pos,
                      const int32_t *e0, const int32_t *e1, uint32_t len,
                      int32_t *y0, int32_t *y1) {
    const int32_t *x = &buf[pos];
    int64_t a0 = 0, a1 = 0;
    for (uint32_t i = 0u; i < len; ++i) {
        a0 += (int64_t)e0[i] * (int64_t)x[i];
        a1 += (int64_t)e1[i] * (int64_t)x[i];
    }
    *y0 = ref_q59_to_q29(a0);
    *y1 = ref_q59_to_q29(a1);
}

static int32_t ref_vol(ref_ch_t *ch, int32_t s_q29, int32_t t_q31, int32_t a_q31) {
    if (t_q31 < 0) t_q31 = 0;
    if (a_q31 < 0) a_q31 = 0;
    int32_t g = (ch->vol_gain_q31 < 0) ? 0 : ch->vol_gain_q31;
    if (g != t_q31) {
        int32_t step = (int32_t)ref_floor_div_pow2((int64_t)(t_q31 - g) * (int64_t)a_q31, 31u);
        g = (step == 0) ? t_q31 : (g + step);
        ch->vol_gain_q31 = g;
    }
    if (g == INT32_MAX) return s_q29;
    return (int32_t)ref_floor_div_pow2((int64_t)s_q29 * (int64_t)g, 31u);
}

static int32_t ref_quantize(ref_ch_t *ch, int32_t s_q29, uint8_t bits,
                            uint8_t dither, uint8_t shaper, uint8_t osr) {
    if (bits < 14u) bits = 14u;
    if (bits > 24u) bits = 24u;
    uint8_t eff_sh = (osr <= DSPMAX_OSR_1X) ? DSPMAX_SHAPER_OFF : shaper;
    uint8_t eff_dt = (dither < DSPMAX_DITHER_COUNT) ? dither : DSPMAX_DITHER_HP_TPDF;
    if (eff_dt == DSPMAX_DITHER_OFF && eff_sh >= DSPMAX_SHAPER_2ND) {
        eff_dt = DSPMAX_DITHER_HP_TPDF;
    }
    uint32_t margin = 0u;
    if (eff_sh >= DSPMAX_SHAPER_2ND) margin = 4u;
    else if (eff_sh == DSPMAX_SHAPER_1ST) margin = 2u;
    else if (eff_dt != DSPMAX_DITHER_OFF) margin = 1u;

    const int64_t fs_i  = (int64_t)(1u << (bits - 1u));
    const int64_t scale = fs_i - (int64_t)margin;
    const int64_t v_q32 = (int64_t)s_q29 * scale * INT64_C(8);
    int64_t d_q32 = 0;
    if (eff_dt == DSPMAX_DITHER_HP_TPDF) {
        int32_t r = (int32_t)prng_next_u32(&ch->prng_state);
        d_q32 = (int64_t)r - (int64_t)ch->dither_prev;
        ch->dither_prev = r;
    } else if (eff_dt == DSPMAX_DITHER_TPDF) {
        d_q32 = (int64_t)(int32_t)prng_next_u32(&ch->prng_state) +
                (int64_t)(int32_t)prng_next_u32(&ch->prng_state);
    }
    int64_t shaped = v_q32;
    if (eff_sh == DSPMAX_SHAPER_1ST) {
        shaped = v_q32 - ch->ns_err1_q32;
    } else if (eff_sh >= DSPMAX_SHAPER_2ND) {
        shaped = v_q32 -
                 (ref_floor_div_pow2(ch->ns_err1_q32, 16u) * FIR_NS2_C1_Q16) -
                 (ref_floor_div_pow2(ch->ns_err2_q32, 16u) * FIR_NS2_C2_Q16);
    }
    int64_t qi = ref_floor_div_pow2(shaped + d_q32 + (INT64_C(1) << 31), 32u);
    if (qi > fs_i - 1) qi = fs_i - 1;
    if (qi < -fs_i)    qi = -fs_i;

    if (eff_sh != DSPMAX_SHAPER_OFF) {
        int64_t err = qi * INT64_C(4294967296) - shaped;
        const int64_t lim = INT64_C(2) << 32;
        if (err >  lim) err =  lim;
        if (err < -lim) err = -lim;
        ch->ns_err2_q32 = ch->ns_err1_q32;
        ch->ns_err1_q32 = err;
    } else {
        ch->ns_err1_q32 = 0;
        ch->ns_err2_q32 = 0;
    }
    return (int32_t)qi * (int32_t)(1u << (24u - bits));
}

static void ref_process(ref_ch_t *ch, int32_t in_32, const dspmax_runtime_config_t *cfg,
                        int32_t t_q31, int32_t a_q31, int32_t *out) {
    const int32_t x_q29 = (int32_t)ref_floor_div_pow2((int64_t)in_32, 2u);
    if (cfg->osr_factor <= DSPMAX_OSR_1X || cfg->filter_mode == DSPMAX_FILTER_NOS) {
        for (uint32_t i = 0u; i < cfg->osr_factor; ++i) {
            int32_t v = ref_vol(ch, x_q29, t_q31, a_q31);
            out[i] = ref_quantize(ch, v, cfg->output_bits, cfg->dither_enabled,
                                  cfg->shaper_order, cfg->osr_factor);
        }
        return;
    }
    int32_t s1[2];
    hb_push(ch->s1, &ch->s1_pos, FIR_S1_HIST, x_q29);
    switch (cfg->filter_mode) {
        case DSPMAX_FILTER_SLOW:
            ref_hb(ch->s1, ch->s1_pos, g_q_s1_slow, g_hb_s1_slow.len, g_hb_s1_slow.center, &s1[0], &s1[1]);
            break;
        case DSPMAX_FILTER_APODIZING:
            ref_sym_poly2(ch->s1, ch->s1_pos, g_q0_apod, g_q1_apod, g_sym_apod.len, &s1[0], &s1[1]);
            break;
        case DSPMAX_FILTER_MIN_SHARP:
            if (cfg->osr_factor == 8)
                ref_poly2(ch->s1, ch->s1_pos, g_audio8_even, g_audio8_odd, 112, &s1[0], &s1[1]);
            else
                ref_poly2(ch->s1, ch->s1_pos, g_q0_min_sharp, g_q1_min_sharp, g_p2_min_sharp.len, &s1[0], &s1[1]);
            break;
        case DSPMAX_FILTER_MIN_SLOW:
            ref_poly2(ch->s1, ch->s1_pos, g_q0_min_slow, g_q1_min_slow, g_p2_min_slow.len, &s1[0], &s1[1]);
            break;
        case DSPMAX_FILTER_LOW_DISP:
            ref_poly2(ch->s1, ch->s1_pos, g_q0_low_disp, g_q1_low_disp, g_p2_low_disp.len, &s1[0], &s1[1]);
            break;
        case DSPMAX_FILTER_SUPER_SLOW:
            ref_poly2(ch->s1, ch->s1_pos, g_q0_super_slow, g_q1_super_slow, g_p2_super_slow.len, &s1[0], &s1[1]);
            break;
        default:
            if (cfg->osr_factor >= 4)
                ref_hb(ch->s1, ch->s1_pos, g_ref8, 176, 87, &s1[0], &s1[1]);
            else
                ref_hb(ch->s1, ch->s1_pos, g_q_s1_sharp, g_hb_s1_sharp.len, g_hb_s1_sharp.center, &s1[0], &s1[1]);
            break;
    }
    if (cfg->osr_factor == DSPMAX_OSR_2X) {
        for (uint32_t i = 0u; i < 2u; ++i) {
            int32_t v = ref_vol(ch, s1[i], t_q31, a_q31);
            out[i] = ref_quantize(ch, v, cfg->output_bits, cfg->dither_enabled,
                                  cfg->shaper_order, cfg->osr_factor);
        }
        return;
    }
    int32_t s2[4];
    for (uint32_t i = 0u; i < 2u; ++i) {
        hb_push(ch->s2, &ch->s2_pos, FIR_S2_HIST, s1[i]);
        ref_hb(ch->s2, ch->s2_pos, g_q_s2, g_hb_s2.len, g_hb_s2.center, &s2[2u * i], &s2[2u * i + 1u]);
    }
    if (cfg->osr_factor == DSPMAX_OSR_4X) {
        for (uint32_t i = 0u; i < 4u; ++i) {
            int32_t v = ref_vol(ch, s2[i], t_q31, a_q31);
            out[i] = ref_quantize(ch, v, cfg->output_bits, cfg->dither_enabled,
                                  cfg->shaper_order, cfg->osr_factor);
        }
        return;
    }
    for (uint32_t i = 0u; i < 4u; ++i) {
        int32_t q0, q1;
        hb_push(ch->s3, &ch->s3_pos, FIR_S3_HIST, s2[i]);
        ref_hb(ch->s3, ch->s3_pos, g_q_s3, g_hb_s3.len, g_hb_s3.center, &q0, &q1);
        int32_t y0 = ref_vol(ch, q0, t_q31, a_q31);
        int32_t y1 = ref_vol(ch, q1, t_q31, a_q31);
        out[2u * i]      = ref_quantize(ch, y0, cfg->output_bits, cfg->dither_enabled,
                                        cfg->shaper_order, cfg->osr_factor);
        out[2u * i + 1u] = ref_quantize(ch, y1, cfg->output_bits, cfg->dither_enabled,
                                        cfg->shaper_order, cfg->osr_factor);
    }
}

/* ----------------------------------------------------------------------------
 * Test Helpers
 * ---------------------------------------------------------------------------- */
static void check_l1_bound(const char *name, const int32_t *e, uint32_t len, uint32_t max_in_scale) {
    uint64_t l1 = 0u;
    for (uint32_t i = 0u; i < len; ++i) {
        int64_t v = (int64_t)e[i];
        l1 += (uint64_t)((v < 0) ? -v : v);
    }
    /* Worst-case |acc| <= l1 * max_in_scale must fit in INT64_MAX (2^63 - 1) */
    assert(l1 <= (uint64_t)(INT64_MAX / (int64_t)max_in_scale));
    printf("  [L1] %-14s | sum|e| (Q2.30) = %.6f | max |acc| <= %" PRIu64 "\n",
           name, (double)l1 / (double)(1ULL << 30), l1 * (uint64_t)max_in_scale);
}

static void check_output_bounds(const int32_t *out, uint32_t n, uint8_t bits) {
    const int32_t lsb = (int32_t)(1u << (24u - bits));
    for (uint32_t i = 0u; i < n; ++i) {
        assert(out[i] >= -8388608 && out[i] <= 8388607);
        assert((out[i] % lsb) == 0);
    }
}

static void run_case(dspmax_filter_mode_t flt, uint8_t osr, uint8_t bits,
                     bool dither, uint8_t shaper, int32_t target_gain, int32_t alpha,
                     const int32_t *inputs, uint32_t n_in) {
    dspmax_runtime_config_t cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
    cfg.filter_mode    = flt;
    cfg.osr_factor     = osr;
    cfg.output_bits    = bits;
    cfg.dither_enabled = dither;
    cfg.shaper_order   = shaper;

    dspmax_channel_state_t dut;
    ref_ch_t               ref;
    dspmax_channel_init(&dut, 0x12345678u);
    memset(&ref, 0, sizeof(ref));
    ref.prng_state = 0x12345678u;

    /* Start half of runs already at target gain, half ramping from 0 */
    if ((n_in & 1u) == 0u && target_gain >= 0) {
        dut.vol_gain_q31 = target_gain;
        ref.vol_gain_q31 = target_gain;
    }

    for (uint32_t i = 0u; i < n_in; ++i) {
        int32_t out_dut[8] = { 0 };
        int32_t out_ref[8] = { 0 };
        dspmax_process_sample(&dut, inputs[i], &cfg, target_gain, alpha, out_dut);
        ref_process(&ref, inputs[i], &cfg, target_gain, alpha, out_ref);
        check_output_bounds(out_dut, osr, bits);
        for (uint8_t k = 0u; k < osr; ++k) {
            assert(out_dut[k] == out_ref[k]);
        }
    }
}

int main(void) {
    dspmax_filter_design_init();
    printf("=== DSPMax DSP-01 Host Verification ===\n");

    check_l1_bound("REF8", g_ref8, 176, 1u << 29);
    check_l1_bound("AUDIO8_E", g_audio8_even, 112, 1u << 29);
    check_l1_bound("AUDIO8_O", g_audio8_odd, 112, 1u << 29);
    check_l1_bound("S1_SHARP",      g_q_s1_sharp,    FIR_HB_HIST(FIR_S1_SHARP_TAPS), 1u << 29);
    check_l1_bound("S1_SLOW",       g_q_s1_slow,     FIR_HB_HIST(FIR_S1_SLOW_TAPS),  1u << 29);
    check_l1_bound("S1_APOD_E0",    g_q0_apod,       FIR_HB_HIST(FIR_S1_APOD_TAPS),  1u << 29);
    check_l1_bound("S1_APOD_E1",    g_q1_apod,       FIR_HB_HIST(FIR_S1_APOD_TAPS) - 1u, 1u << 29);
    check_l1_bound("S1_MIN_SHARP0", g_q0_min_sharp,  FIR_S1_MIN_SHARP_TAPS / 2u, 1u << 29);
    check_l1_bound("S1_MIN_SHARP1", g_q1_min_sharp,  FIR_S1_MIN_SHARP_TAPS / 2u, 1u << 29);
    check_l1_bound("S1_MIN_SLOW0",  g_q0_min_slow,   FIR_S1_MIN_SLOW_TAPS / 2u,  1u << 29);
    check_l1_bound("S1_LOW_DISP0",  g_q0_low_disp,   FIR_S1_LOW_DISP_TAPS / 2u,  1u << 29);
    check_l1_bound("S1_SS0",        g_q0_super_slow, FIR_S1_SUPER_SLOW_TAPS / 2u, 1u << 29);
    check_l1_bound("S2_HALFBAND",   g_q_s2,          FIR_S2_HIST, (uint32_t)INT32_MAX);
    check_l1_bound("S3_HALFBAND",   g_q_s3,          FIR_S3_HIST, (uint32_t)INT32_MAX);

    /* 1. Direct regression for negative sample_q29 in dspmax_quantize_dither() across all word widths */
    static const uint8_t k_bits[5] = { 14u, 16u, 18u, 20u, 24u };
    static const uint8_t k_osrs[4] = { 1u, 2u, 4u, 8u };
    static const int32_t k_q29_extremes[7] = {
        -2147483647, -(1 << 29), -(1 << 28), -1, 0, (1 << 29) - 1, 2147483647
    };
    for (uint32_t b = 0u; b < 5u; ++b) {
        for (uint32_t s = 0u; s < 3u; ++s) {
            for (uint32_t o = 0u; o < 4u; ++o) {
                for (uint32_t d = 0u; d < DSPMAX_DITHER_COUNT; ++d) {
                    dspmax_channel_state_t dut;
                    ref_ch_t               ref;
                    dspmax_channel_init(&dut, 0xCAFEBABEu);
                    memset(&ref, 0, sizeof(ref));
                    ref.prng_state = 0xCAFEBABEu;
                    for (uint32_t v = 0u; v < 7u; ++v) {
                        int32_t q_dut = dspmax_quantize_dither(&dut, k_q29_extremes[v],
                                                               k_bits[b], (uint8_t)d, (uint8_t)s, k_osrs[o]);
                        int32_t q_ref = ref_quantize(&ref, k_q29_extremes[v],
                                                     k_bits[b], (uint8_t)d, (uint8_t)s, k_osrs[o]);
                        assert(q_dut == q_ref);
                        check_output_bounds(&q_dut, 1u, k_bits[b]);
                    }
                }
            }
        }
    }

    /* 2. Build deterministic stimulus vectors (512 samples each):
     *    silence, +FS, -FS, impulse, alternating extremes, worst-case sign-matched to S1_SHARP, PRNG */
    enum { N_STIM = 512 };
    static int32_t stim_silence[N_STIM];
    static int32_t stim_pos_fs[N_STIM];
    static int32_t stim_neg_fs[N_STIM];
    static int32_t stim_impulse[N_STIM];
    static int32_t stim_alt[N_STIM];
    static int32_t stim_worst_sharp[N_STIM];
    static int32_t stim_prng[N_STIM];
    static int32_t stim_recovery[N_STIM];

    uint32_t rng = 0x9E3779B9u;
    for (uint32_t i = 0u; i < N_STIM; ++i) {
        stim_silence[i] = 0;
        stim_pos_fs[i]  = INT32_MAX;
        stim_neg_fs[i]  = INT32_MIN;
        stim_impulse[i] = (i == 16u) ? INT32_MAX : ((i == 144u) ? INT32_MIN : 0);
        stim_alt[i]     = (i & 1u) ? INT32_MAX : INT32_MIN;
        const uint32_t s1_idx = i % FIR_HB_HIST(FIR_S1_SHARP_TAPS);
        stim_worst_sharp[i] = (g_q_s1_sharp[s1_idx] >= 0) ? INT32_MAX : INT32_MIN;
        stim_prng[i]    = (int32_t)prng_next_u32(&rng);
        stim_recovery[i] = (i < 160u) ? stim_worst_sharp[i] : 0;
    }

    const int32_t *stims[8] = {
        stim_silence, stim_pos_fs, stim_neg_fs, stim_impulse,
        stim_alt, stim_worst_sharp, stim_prng, stim_recovery
    };
    const int32_t gains[5] = { 0, INT32_MAX / 4, INT32_MAX / 2, INT32_MAX, -100 };

    /* 3. Sweep all 8 filters x 4 OSR x 5 bit widths x dither x shaper x gains x stimuli */
    uint32_t total_cases = 0u;
    for (uint32_t flt = 0u; flt <= (uint32_t)DSPMAX_FILTER_NOS; ++flt) {
        for (uint32_t o = 0u; o < 4u; ++o) {
            for (uint32_t st_idx = 0u; st_idx < 8u; ++st_idx) {
                uint8_t bits   = k_bits[(flt + o + st_idx) % 5u];
                bool    dither = ((st_idx & 1u) == 0u);
                uint8_t shaper = (uint8_t)((flt + o + st_idx) % 3u);
                int32_t gain   = gains[(flt + st_idx) % 5u];
                int32_t alpha  = (gain == INT32_MAX) ? INT32_MAX : (INT32_MAX / 16);
                run_case((dspmax_filter_mode_t)flt, k_osrs[o], bits, dither, shaper,
                         gain, alpha, stims[st_idx], N_STIM);
                total_cases++;
            }
        }
    }

    /* 4. Focused Stage-2 / Stage-3 worst-case test across all bit widths & shapers */
    for (uint32_t b = 0u; b < 5u; ++b) {
        for (uint32_t s = 0u; s < 3u; ++s) {
            run_case(DSPMAX_FILTER_SHARP, 8u, k_bits[b], true, (uint8_t)s,
                     INT32_MAX, INT32_MAX, stim_worst_sharp, N_STIM);
            run_case(DSPMAX_FILTER_SLOW, 8u, k_bits[b], false, (uint8_t)s,
                     INT32_MAX, INT32_MAX, stim_recovery, N_STIM);
            total_cases += 2u;
        }
    }

    printf("PASS: %" PRIu32 " matrix/stress runs + quantizer extreme tests matched reference bit-for-bit.\n",
           total_cases);
    return 0;
}
