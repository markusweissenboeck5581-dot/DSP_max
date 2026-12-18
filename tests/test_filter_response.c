/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#define DSPMAX_TEST_LEGACY_FIR 1
#include "fir_filter.c"

/* Measure stage 1 through the production Q3.29 path and 24-bit quantizer.
 * A half-scale impulse at 2x gives a DC sum of 2^23 output units. */
static double response(const int32_t *h, unsigned n, double hz) {
    double re = 0, im = 0;
    for (unsigned i = 0; i < n; ++i) {
        const double a = 2 * M_PI * hz * i / 88200.0;
        re += h[i] * cos(a);
        im -= h[i] * sin(a);
    }
    return hypot(re, im) / 8388608.0;
}

int main(void) {
    dspmax_filter_design_init();
    for (int id = 0; id < DSPMAX_FILTER_NOS; ++id) {
        dspmax_runtime_config_t cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
        cfg.filter_mode = (dspmax_filter_mode_t)id;
        cfg.osr_factor = 2;
        cfg.output_bits = 24;
        cfg.dither_enabled = false;
        cfg.shaper_order = DSPMAX_SHAPER_OFF;
        dspmax_channel_state_t ch;
        dspmax_channel_init(&ch, 1);
        ch.vol_gain_q31 = INT32_MAX;
        int32_t h[256];
        unsigned peak = 0;
        for (unsigned i = 0; i < 256; i += 2)
            dspmax_process_sample(&ch, i ? 0 : (1 << 30), &cfg, INT32_MAX, 0, h + i);
        for (unsigned i = 1; i < 256; ++i)
            if (fabs((double)h[i]) > fabs((double)h[peak])) peak = i;
        double stop = 0;
        for (unsigned f = 24100; f <= 44100; f += 10)
            stop = fmax(stop, response(h, 256, f));
        const double dc = response(h, 256, 0);
        const double top = response(h, 256, 20000);
        printf("ID %d: DC %.6f, 20 kHz %.5f dB, worst sampled image %.2f dB, peak %u\n",
               id, dc, 20*log10(top), 20*log10(stop), peak);
        assert(fabs(dc - 1) < 0.0001);
        if (id == DSPMAX_FILTER_SHARP) {
            assert(fabs(top - 1) < 0.001 && stop < 0.001);
            assert(peak == 127);
        } else if (id == DSPMAX_FILTER_SLOW) {
            assert(peak == 31 && top > 0.94 && top < 0.96 && stop < 0.055);
        } else if (id == DSPMAX_FILTER_MIN_SHARP) {
            assert(peak == 5 && top > 0.88 && top < 0.90 && stop < 0.00011);
        }
    }
    return 0;
}
