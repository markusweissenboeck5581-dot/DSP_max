/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */
#include <assert.h>
#include "york_sync.h"

int main(void) {
    assert(ext_mclk_core_hz(true, DSPMAX_CLK_FAMILY_44K, 512000000) == 508000000);
    assert(ext_mclk_core_hz(true, DSPMAX_CLK_FAMILY_48K, 508000000) == 480000000);
    assert(ext_mclk_core_hz(true, DSPMAX_CLK_FAMILY_44K, 480000000) == 508000000);
    assert(ext_mclk_core_hz(false, DSPMAX_CLK_FAMILY_44K, 508000000) == 512000000);
    assert(ext_mclk_core_hz(true, DSPMAX_CLK_FAMILY_48K, 307200000) == 307200000);
    assert(ext_mclk_core_hz(false, DSPMAX_CLK_FAMILY_44K, 307200000) == 307200000);
    assert(ext_mclk_half_cycles(508000000, DSPMAX_CLK_FAMILY_44K) == 14);
    assert(ext_mclk_half_cycles(480000000, DSPMAX_CLK_FAMILY_48K) == 12);
    const unsigned cores[] = {307200000,381000000,404000000,408000000,424000000,432000000,
                              480000000,508000000,512000000};
    for (unsigned i = 0; i < sizeof(cores)/sizeof(*cores); i++) {
        const unsigned sys = cores[i], half = ext_mclk_half_cycles(sys, DSPMAX_CLK_FAMILY_48K);
        assert(half >= 8 && half <= 15 && half * 50000000u >= sys);
        assert((48u * half + 8u) * 768768u < sys);
        const unsigned slow = ext_mclk_half_cycles(sys, DSPMAX_CLK_FAMILY_44K);
        assert(slow >= 8 && slow <= 15 && slow * 50000000u >= sys);
        assert((48u * slow + 8u) * 706306u < sys);
    }

    dspmax_runtime_config_t cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
    assert(cfg.clk_source == DSPMAX_CLK_SRC_EXT_MCLK && ext_mclk_supported(&cfg));
    assert(cfg.auto_fs && ext_mclk_pulses_per_frame(cfg.sample_rate_hz, cfg.osr_factor, cfg.dac_mode) == 32u);
    assert(ext_mclk_use_fast_pcm1704(&cfg));
    assert(cfg.clk_mode == DSPMAX_CLK_ASYNC_VCXO && cfg.fifo_target_frames == 64u);

    /* All 19 Multibit DACs without MCLK input support ext MCLK (PCM1704 SE only). */
    unsigned multibit_count = 0;
    for (unsigned id = 0; id < DP_COUNT; ++id) {
        cfg.input_source = DSPMAX_INPUT_I2S_SLAVE;
        cfg.dac_profile  = id;
        cfg.dac_mode     = dac_profiles[id].normal;
        const bool is_mb = (id != DP_MANUAL && id != DP_SAA7350 &&
                            id != DP_I2S16 && id != DP_I2S24 && id != DP_AD1852);
        assert(dac_is_multibit_no_mclk(id) == is_mb);
        assert(ext_mclk_supported(&cfg) == is_mb);
        cfg.dac_mode = dac_format_for(dac_profiles[id].normal)->balanced;
        assert(ext_mclk_supported(&cfg) == (is_mb && id != DP_PCM1704));
        if (is_mb) ++multibit_count;
    }
    assert(multibit_count == 19u);

    /* Fast clkdiv=1.0 path only for PCM1704 SE at 32 MCLK/word. */
    cfg.dac_profile = DP_PCM1704;
    cfg.dac_mode = DSPMAX_DAC_BURRBROWN_24_BAL;
    cfg.osr_factor = 16;
    assert(!ext_mclk_supported(&cfg) && !ext_mclk_use_fast_pcm1704(&cfg));
    cfg.dac_mode = DSPMAX_DAC_BURRBROWN_24;
    cfg.osr_factor = 8;
    assert(ext_mclk_supported(&cfg) && !ext_mclk_use_fast_pcm1704(&cfg));

    for (unsigned source=0;source<=DSPMAX_CLK_SRC_EXT_MCLK;source++) {
        dspmax_runtime_config_t x=cfg;
        x.clk_source=source;
        x.dac_profile=DP_TDA1541A;
        x.dac_mode=DSPMAX_DAC_TDA1541_SIM_BAL;
        x.dem_mode=DSPMAX_DEM_8X;
        x.dem_spread=DSPMAX_DEM_SPREAD_3PCT;
        gp20_normalize(&x);
        bool enabled=source==DSPMAX_CLK_SRC_EXT_MCLK;
        assert(x.dac_mode==(enabled ? DSPMAX_DAC_TDA1541_SIM_BAL : DSPMAX_DAC_TDA1541_SIM));
        assert((x.dem_mode!=DSPMAX_DEM_OFF)==enabled);
        assert((x.dem_spread!=DSPMAX_DEM_SPREAD_OFF)==enabled);
        x.dac_profile=DP_PCM58;
        x.dac_mode=DSPMAX_DAC_BURRBROWN_18_BAL;
        gp20_normalize(&x);
        assert(x.dem_mode==DSPMAX_DEM_OFF && x.dem_spread==DSPMAX_DEM_SPREAD_OFF);
        assert((x.dac_mode==DSPMAX_DAC_BURRBROWN_18_BAL)==enabled);
    }

    assert(osr_for_target(4,192000,4)==1 && osr_for_target(4,44100,16)==4);
    assert(osr_for_target(0,48000,16)==1 && osr_for_target(8,96000,8)==4);
    assert(clock_source_allowed(&cfg,DSPMAX_CLK_SRC_BCLK) && !gp13_available(&cfg));
    assert(!clock_source_allowed(&cfg,DSPMAX_CLK_SRC_AUTO));
    assert(!clock_source_allowed(&cfg,DSPMAX_CLK_SRC_EXT_TCXO));
    ext_mclk_sync_t monitor = {0};
    for (unsigned i=0; i<50000; ++i) assert(!sync_drift(&monitor,64+i%4));
    assert(!sync_drift(&monitor,80) && !sync_drift(&monitor,64));
    for (unsigned i=0;i<4;i++) assert(sync_drift(&monitor,52)==(i==3));
    assert(!ext_mclk_check(&monitor,0,0,24576,48000,48000,8));
    monitor=(ext_mclk_sync_t){0};
    assert(!bclk_check(&monitor,0,0,48000,48000));
    assert(!bclk_check(&monitor,200000,4800,48000,48000));
    assert(bclk_check(&monitor,400000,14400,48000,48000));
    assert(!bclk_check(&monitor,420000,14400,48000,48000));
    /* Non-I2S inputs reject ext MCLK. */
    cfg.input_source = DSPMAX_INPUT_SIGGEN;
    assert(!ext_mclk_supported(&cfg));
    cfg.input_source = DSPMAX_INPUT_SPDIF;
    assert(!ext_mclk_supported(&cfg));

    /* Pulses per frame across rates, OSRs and TDA1541 staggered (2 samples/wrap). */
    assert(ext_mclk_pulses_per_frame(44100, 16, DSPMAX_DAC_BURRBROWN_24) == 32u);
    assert(ext_mclk_pulses_per_frame(44100, 8,  DSPMAX_DAC_TDA1541_SIM)  == 64u);
    assert(ext_mclk_pulses_per_frame(44100, 8,  DSPMAX_DAC_TDA1541_STAG) == 128u);
    assert(ext_mclk_pulses_per_frame(44100, 4,  DSPMAX_DAC_TDA1540)      == 128u);
    assert(ext_mclk_pulses_per_frame(48000, 1,  DSPMAX_DAC_I2S_16)       == 512u);
    assert(ext_mclk_pulses_per_frame(192000, 4, DSPMAX_DAC_BURRBROWN_24) == 32u);

    /* Passive GP20 qualification across all 6 sample rates and multiple OSRs. */
    const unsigned rates[] = {44100, 48000, 88200, 96000, 176400, 192000};
    for (unsigned i = 0; i < 6; ++i) {
        const unsigned fs = rates[i], max_osr = 16u >> (i / 2);
        const unsigned khz = i % 2 ? 24576 : 22578;
        for (unsigned osr = max_osr; osr >= 1u; osr >>= 1) {
            uint32_t t = UINT32_MAX - 40000, pos = RX_FRAME_MASK - 1000;
            ext_mclk_sync_t s = {0};
            assert(!ext_mclk_check(&s, t, pos, khz, fs, fs, osr));
            for (unsigned j = 1; j <= 20; ++j) {
                t += 20000;
                pos = (pos + fs / 50) & RX_FRAME_MASK;
                assert(ext_mclk_check(&s, t, pos, khz, fs, fs, osr) == (j >= 10));
            }
            assert(!ext_mclk_check(&s, t, pos, 0, fs, fs, osr));
            assert(!ext_mclk_check(&s, t, pos, khz, 0, fs, osr));
            assert(!ext_mclk_check(&s, t, pos, khz, fs / 2, fs, osr));
            assert(!ext_mclk_check(&s, t, pos, khz / 2, fs, fs, osr));
            assert(!ext_mclk_check(&s, t, pos, khz, fs, fs, osr));
            assert(!ext_mclk_check(&s, t += 200000, pos += fs / 5 - 50, khz, fs, fs, osr));
            assert(ext_mclk_check(&s, t += 200000, pos += fs / 5, khz, fs, fs, osr));
            assert(!ext_mclk_check(&s, t += 200000, pos, khz, fs, fs, osr));
        }
    }
    return 0;
}
