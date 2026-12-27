/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */
#include <assert.h>
#include <stdio.h>
#include "fir_filter.c"
#include "filter_profiles.h"

/* Measure the complete three-stage impulse, including the 24-bit quantizer. */
int main(void) {
    dspmax_filter_design_init();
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
                double a = 2 * M_PI * f * i / 352800.0;
                re += h[i] * cos(a);
                im -= h[i] * sin(a);
            }
            double gain = hypot(re, im) / 33554432.0;
            if (f <= 20000) ripple = fmax(ripple, fabs(20 * log10(gain)));
            else image = fmax(image, gain);
        }
        printf("%s peak %u, ripple %.7f dB, images %.2f dB\n",
               filter_profiles[p].label, peak, ripple, 20 * log10(image));
        fflush(stdout);
        if (cfg.filter_mode == DSPMAX_FILTER_SHARP) {
            assert(peak == 753 && ripple < 0.0001);
            for (unsigned i = 0; i < peak; ++i)
                assert(h[i] == h[2 * peak - i]);
        } else {
            assert(peak >= 70 && peak <= 76 && ripple < 0.002);
        }
        assert(image < 0.00001);
    }
    return 0;
}
