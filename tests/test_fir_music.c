/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */
#include <assert.h>
#include <stdio.h>
#include "fir_filter.c"
#include "filter_profiles.h"

/* Measure the complete three-stage impulse, including the 24-bit quantizer,
 * plus the pre-quantizer Q3.29 Reference response across 2x/4x/8x. */
static void check_reference_q29(unsigned osr) {
    dspmax_channel_state_t ch;
    dspmax_channel_init(&ch, 1);
    enum { N = 2048 };
    int32_t h[N];
    memset(h, 0, sizeof(h));
    const unsigned n_in = N / osr;
    for (unsigned n = 0; n < n_in; ++n) {
        const int32_t x_q29 = n ? 0 : (1 << 28);
        int32_t s1[2];
        hb_push(ch.s1, &ch.s1_pos, FIR_S1_HIST, x_q29);
        if (osr >= DSPMAX_OSR_4X)
            hb_interp2(ch.s1, ch.s1_pos, HB_PARAMS(g_ref8), &s1[0], &s1[1]);
        else
            hb_interp2(ch.s1, ch.s1_pos, HB_PARAMS(g_q_s1_sharp), &s1[0], &s1[1]);
        if (osr == DSPMAX_OSR_2X) {
            h[2u * n] = s1[0];
            h[2u * n + 1u] = s1[1];
            continue;
        }
        int32_t s2[4];
        for (unsigned i = 0; i < 2u; ++i) {
            hb_push(ch.s2, &ch.s2_pos, FIR_S2_HIST, s1[i]);
            hb_interp2_wide(ch.s2, ch.s2_pos, HB_PARAMS(g_q_s2), &s2[2u * i], &s2[2u * i + 1u]);
        }
        if (osr == DSPMAX_OSR_4X) {
            memcpy(&h[4u * n], s2, sizeof(s2));
            continue;
        }
        for (unsigned i = 0; i < 4u; ++i) {
            hb_push(ch.s3, &ch.s3_pos, FIR_S3_HIST, s2[i]);
            hb_interp2_wide(ch.s3, ch.s3_pos, HB_PARAMS(g_q_s3), &h[8u * n + 2u * i], &h[8u * n + 2u * i + 1u]);
        }
    }
    const double fs_out = 44100.0 * (double)osr;
    const double dc_norm = (double)(1 << 28) * (double)osr;
    double ripple = 0.0, image = 0.0;
    for (unsigned f = 0; f <= (unsigned)(fs_out / 2.0); f += 50) {
        if (f > 20000 && f < 24100) continue;
        double re = 0.0, im = 0.0;
        for (unsigned i = 0; i < N; ++i) {
            if (h[i] == 0) continue;
            const double a = 2.0 * M_PI * (double)f * (double)i / fs_out;
            re += (double)h[i] * cos(a);
            im -= (double)h[i] * sin(a);
        }
        const double gain = hypot(re, im) / dc_norm;
        if (f <= 20000) ripple = fmax(ripple, fabs(20.0 * log10(gain)));
        else image = fmax(image, gain);
    }
    const double image_db = 20.0 * log10(image);
    printf("Reference %ux Q3.29 ripple %.7f dB, images %.2f dB\n", osr, ripple, image_db);
    fflush(stdout);
    assert(ripple < 0.0001);
    assert(image_db < (osr >= DSPMAX_OSR_4X ? -150.0 : -145.0));
}

int main(void) {
    dspmax_filter_design_init();
    check_reference_q29(2);
    check_reference_q29(4);
    check_reference_q29(8);
    for (unsigned p = 0; p < FILTER_PROFILE_COUNT; ++p) {
        dspmax_runtime_config_t cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
        cfg.filter_mode = filter_profiles[p].id;
        cfg.osr_factor = 8;
        cfg.output_bits = 24;
        cfg.dither_enabled = false;
        cfg.shaper_order = DSPMAX_SHAPER_OFF;
        dspmax_channel_state_t ch;
        dspmax_channel_init(&ch, 1);
        ch.vol_gain_q31 = INT32_MAX;
        enum { N = 2048 };
        int32_t h[N];
        unsigned peak = 0;
        for (unsigned i = 0; i < N; i += 8)
            dspmax_process_sample(&ch, i ? 0 : (1 << 30), &cfg, INT32_MAX, 0, h + i);
        for (unsigned i = 1; i < N; ++i)
            if (fabs(h[i] * 1.0) > fabs(h[peak] * 1.0)) peak = i;
        double ripple = 0, image = 0;
        for (unsigned f = 0; f <= 176400; f += 50) {
            if (f > 20000 && f < 24100) continue;
            double re = 0, im = 0;
            for (unsigned i = 0; i < N; ++i) {
                if (h[i] == 0) continue;
                double a = 2 * M_PI * f * i / 352800.0;
                re += h[i] * cos(a);
                im -= h[i] * sin(a);
            }
            double gain = hypot(re, im) / 33554432.0;
            if (f <= 20000) ripple = fmax(ripple, fabs(20 * log10(gain)));
            else image = fmax(image, gain);
        }
        printf("%s 24-bit peak %u, ripple %.7f dB, images %.2f dB\n",
               filter_profiles[p].label, peak, ripple, 20 * log10(image));
        fflush(stdout);
        if (cfg.filter_mode == DSPMAX_FILTER_SHARP) {
            assert(peak == 767 && ripple < 0.0001);
            for (unsigned i = 0; i < peak; ++i)
                assert(h[i] == h[2 * peak - i]);
            assert(image < 0.00001);
        } else if (cfg.filter_mode == DSPMAX_FILTER_LEGACY) {
            /* Default DAC = BurrBrown 24b -> SM5847 (>117 dB stopband, linear phase) */
            assert(ripple < 0.00005);
            for (unsigned i = 0; i < peak; ++i)
                assert(h[i] == h[2 * peak - i]);
            assert(20.0 * log10(image) < -117.0);
        } else {
            assert(peak >= 84 && peak <= 92 && ripple < 0.002);
            assert(image < 0.00001);
        }
    }

    /* Verify Legacy DAC-specific profiles: TDA1540 (SAA7030) and TDA1541 (SAA7220) */
    static const struct {
        dspmax_dac_mode_t dac;
        const char       *name;
        unsigned          sb_start;
        double            max_ripple;
        double            max_img_db;
    } k_leg[] = {
        { DSPMAX_DAC_TDA1540,     "SAA7030", 24300u, 0.020, -52.0 },
        { DSPMAX_DAC_TDA1541_SIM, "SAA7220", 24100u, 0.010, -61.0 },
    };
    for (unsigned k = 0; k < 2u; ++k) {
        dspmax_runtime_config_t cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
        cfg.filter_mode    = DSPMAX_FILTER_LEGACY;
        cfg.dac_mode       = k_leg[k].dac;
        cfg.osr_factor     = 4;
        cfg.output_bits    = 24;
        cfg.dither_enabled = false;
        cfg.shaper_order   = DSPMAX_SHAPER_OFF;
        dspmax_channel_state_t ch;
        dspmax_channel_init(&ch, 1);
        ch.vol_gain_q31 = INT32_MAX;
        enum { N4 = 512 };
        int32_t h4[N4];
        unsigned peak = 0;
        for (unsigned i = 0; i < N4; i += 4)
            dspmax_process_sample(&ch, i ? 0 : (1 << 30), &cfg, INT32_MAX, 0, h4 + i);
        for (unsigned i = 1; i < N4; ++i)
            if (fabs(h4[i] * 1.0) > fabs(h4[peak] * 1.0)) peak = i;
        double ripple = 0, image = 0;
        for (unsigned f = 0; f <= 88200; f += 50) {
            if (f > 20000 && f < k_leg[k].sb_start) continue;
            double re = 0, im = 0;
            for (unsigned i = 0; i < N4; ++i) {
                if (h4[i] == 0) continue;
                double a = 2 * M_PI * f * i / 176400.0;
                re += h4[i] * cos(a);
                im -= h4[i] * sin(a);
            }
            double gain = hypot(re, im) / 16777216.0;
            if (f <= 20000) ripple = fmax(ripple, fabs(20 * log10(gain)));
            else image = fmax(image, gain);
        }
        const double img_db = 20.0 * log10(image);
        printf("Legacy %s 4x peak %u, ripple %.5f dB, images %.2f dB\n",
               k_leg[k].name, peak, ripple, img_db);
        fflush(stdout);
        for (unsigned i = 0; i < peak; ++i)
            assert(h4[i] == h4[2 * peak - i]);
        assert(ripple < k_leg[k].max_ripple);
        assert(img_db < k_leg[k].max_img_db);
    }

    /* Verify every single one of the 17 DAC modes routes to the exact Legacy FIR & label */
    for (unsigned d = 0u; d < DSPMAX_DAC_MODE_COUNT; ++d) {
        dspmax_runtime_config_t cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
        cfg.filter_mode    = DSPMAX_FILTER_LEGACY;
        cfg.dac_mode       = (dspmax_dac_mode_t)d;
        cfg.osr_factor     = 2u;
        cfg.output_bits    = 24u;
        cfg.dither_enabled = false;
        cfg.shaper_order   = DSPMAX_SHAPER_OFF;

        const bool is_1540 = (d == DSPMAX_DAC_TDA1540 || d == DSPMAX_DAC_TDA1540_BAL);
        const bool is_1541 = (d == DSPMAX_DAC_TDA1541_SIM || d == DSPMAX_DAC_TDA1541_SIM_BAL ||
                              d == DSPMAX_DAC_TDA1541_STAG);
        const char *chip = filter_legacy_chip_name(cfg.dac_mode);
        const unsigned exp_peak = is_1540 ? ((FIR_LEG_7030_TAPS - 1u) / 2u)
                                : (is_1541 ? ((FIR_LEG_7220_TAPS - 1u) / 2u)
                                           : ((FIR_LEG_5847_TAPS - 1u) / 2u));
        assert(strcmp(chip, is_1540 ? "SAA7030" : (is_1541 ? "SAA7220" : "SM5847")) == 0);

        dspmax_channel_state_t ch;
        dspmax_channel_init(&ch, 1);
        ch.vol_gain_q31 = INT32_MAX;
        unsigned peak = 0;
        int32_t max_v = 0;
        for (unsigned n = 0; n < 120u; ++n) {
            int32_t out[2];
            dspmax_process_sample(&ch, n ? 0 : (1 << 30), &cfg, INT32_MAX, 0, out);
            for (unsigned j = 0; j < 2u; ++j) {
                if (out[j] > max_v) { max_v = out[j]; peak = 2u * n + j; }
            }
        }
        assert(peak == exp_peak);
    }
    return 0;
}
