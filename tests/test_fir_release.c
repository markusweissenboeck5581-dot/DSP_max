/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */
#include <assert.h>
#include <stdio.h>
#include "fir_filter.c"
#include "filter_profiles.h"

#ifdef DSPMAX_TEST_LEGACY_FIR
#error This test must exercise the firmware configuration
#endif

int main(void) {
    dspmax_filter_design_init();
    const float stage1[] = {63.5f, 2.5f, 42.5f};
    assert(FILTER_PROFILE_COUNT == sizeof(stage1) / sizeof(stage1[0]));
    for (unsigned i = 0; i < FILTER_PROFILE_COUNT; ++i) {
        dspmax_runtime_config_t cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
        cfg.filter_mode = filter_profiles[i].id;
        cfg.output_bits = 24;
        cfg.dither_enabled = false;
        cfg.shaper_order = DSPMAX_SHAPER_OFF;
        for (unsigned osr = 1; osr <= 16; osr *= 2) {
            cfg.osr_factor = osr;
            const float expected = osr == 1 ? 0 : (osr >= 4 && i == 0 ? 87.5f : stage1[i])
                + (osr >= 4 ? 6.25f : 0) + (osr >= 8 ? 2.125f : 0) + (osr >= 16 ? 0.4375f : 0);
            assert(dspmax_filter_group_delay_samples(cfg.filter_mode, osr) == expected);
            dspmax_channel_state_t ch;
            dspmax_channel_init(&ch, 1);
            ch.vol_gain_q31 = INT32_MAX;
            unsigned peak = 0;
            int32_t maximum = 0;
            int64_t sum = 0;
            for (unsigned n = 0; n < 220; n++) {
                int32_t out[16];
                dspmax_process_sample(&ch, n ? 0 : (1 << 30), &cfg, INT32_MAX, 0, out);
                for (unsigned j = 0; j < osr; j++) {
                    sum += out[j];
                    if (out[j] > maximum) {
                        maximum = out[j];
                        peak = n * osr + j;
                    }
                }
            }
            const int64_t unity = 4194304LL * osr;
            assert(sum > unity - 1024 && sum < unity + 1024);
            if (cfg.filter_mode != DSPMAX_FILTER_MIN_SHARP || osr <= 2)
                assert(peak == (unsigned)(expected * osr));
        }
    }
    puts("PASS: firmware FIR impulse, gain and latency at 1x/2x/4x/8x/16x");
    return 0;
}
