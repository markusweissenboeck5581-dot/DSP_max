/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */


#pragma once
#include "dspmax_config.h"

/* Hardware format and wiring are independent of DSP quantization.
 * First entry per family is the default when switching DAC types. */
typedef enum { DAC_I2S, DAC_BB, DAC_SIM, DAC_STAG, DAC_1540 } dac_family_t;

typedef struct {
    dac_family_t family;
    uint8_t width;
    dspmax_dac_mode_t normal, balanced;
} dac_format_t;

enum { BCK_AUTO, BCK_STOPPED, BCK_CONTINUOUS };
typedef struct {
    const char *name;
    const char *token;
    dspmax_dac_mode_t normal;
    uint32_t max_rate;
} dac_profile_t;

/* Conservative board limits, not absolute manufacturer ratings. */
static const dac_profile_t dac_profiles[DP_COUNT] = {
    [DP_MANUAL]   = {"Manual", "manual", DSPMAX_DAC_BURRBROWN_24, 768000},
    [DP_PCM56]    = {"PCM56", "pcm56", DSPMAX_DAC_BURRBROWN_16, 384000},
    [DP_PCM58]    = {"PCM58", "pcm58", DSPMAX_DAC_BURRBROWN_18, 768000},
    [DP_PCM61]    = {"PCM61", "pcm61", DSPMAX_DAC_BURRBROWN_18, 768000},
    [DP_PCM1702]  = {"PCM1702", "pcm1702", DSPMAX_DAC_BURRBROWN_20, 768000},
    [DP_PCM1704]  = {"PCM1704", "pcm1704", DSPMAX_DAC_BURRBROWN_24, 768000},
    [DP_AD1852]   = {"AD1852 I2S", "ad1852", DSPMAX_DAC_I2S_32,       384000}, /* Legacy alias -> DP_I2S24 */
    [DP_AD1860]   = {"AD1860", "ad1860", DSPMAX_DAC_BURRBROWN_18, 384000},
    [DP_AD1862]   = {"AD1862", "ad1862", DSPMAX_DAC_BURRBROWN_20, 384000} /* Reserve LE setup, width and hold at all core clocks */,
    [DP_AD1864]   = {"AD1864", "ad1864", DSPMAX_DAC_BURRBROWN_18, 384000},
    [DP_AD1865]   = {"AD1865", "ad1865", DSPMAX_DAC_BURRBROWN_18, 384000},
    [DP_TDA1387]  = {"TDA1387", "tda1387", DSPMAX_DAC_I2S_16,       384000},
    [DP_TDA1541]  = {"TDA1541", "tda1541", DSPMAX_DAC_TDA1541_SIM,  192000},
    [DP_TDA1541A] = {"TDA1541A", "tda1541a", DSPMAX_DAC_TDA1541_SIM,  192000}, /* LE <= 200 kHz */
    [DP_TDA1540]  = {"TDA1540", "tda1540", DSPMAX_DAC_TDA1540,      192000},
    [DP_I2S16]    = {"I2S 16 Generic", "i2s16", DSPMAX_DAC_I2S_16,  384000},
    [DP_I2S24]    = {"I2S 24/32 Generic", "i2s24", DSPMAX_DAC_I2S_32, 384000},
    [DP_PCM63]    = {"PCM63", "pcm63", DSPMAX_DAC_BURRBROWN_20,     768000},
    [DP_PCM1700]  = {"PCM1700", "pcm1700", DSPMAX_DAC_BURRBROWN_18, 384000},
    [DP_AD1856]   = {"AD1856", "ad1856", DSPMAX_DAC_BURRBROWN_16,   384000},
    [DP_AD1861]   = {"AD1861", "ad1861", DSPMAX_DAC_BURRBROWN_18,   384000},
    [DP_TDA1543]  = {"TDA1543", "tda1543", DSPMAX_DAC_I2S_16,       192000},
    [DP_TDA1545A] = {"TDA1545A", "tda1545a", DSPMAX_DAC_BURRBROWN_16, 384000},
    [DP_SAA7350]  = {"SAA7350", "saa7350", DSPMAX_DAC_BURRBROWN_20,   384000},
};
_Static_assert(DP_COUNT <= 64, "profile storage");

static inline bool dac_bck_selectable(unsigned id) {
    return id == DP_PCM1702 || id == DP_PCM1704;
}

static inline bool dac_ad_latch(unsigned id) {
    return (id >= DP_AD1860 && id <= DP_AD1865) || id == DP_AD1856 || id == DP_AD1861;
}

/* SAA7350 (Westlake): internal 1-bit SDM is the sole noise shaper; RP2350 shaper stays OFF. */
static inline bool dac_no_shaper(unsigned id) {
    return id == DP_SAA7350;
}

/* Multibit DACs without an MCLK input: external MCLK sync (GP20) is their standard mode.
 * DACs with an MCLK input (SAA7350, I2S 16/24/32 Generic, AD1852) and Manual use INT/EXT/AUTO. */
static inline bool dac_is_multibit_no_mclk(unsigned id) {
    if (id == DP_MANUAL || id >= DP_COUNT) return false;
    return id != DP_SAA7350 && id != DP_I2S16 && id != DP_I2S24 && id != DP_AD1852;
}

static inline unsigned dac_bb_cycles(unsigned bits, unsigned id, unsigned clock) {
    if (id == DP_SAA7350) return 60; /* Fig. 7: 40 data + 20 WSI=1 pause (1/24 fs > 1/32 fs) */
    if (dac_bck_selectable(id) && clock == BCK_CONTINUOUS) return 2u * bits;
    if (bits == 24) return 54;
    if (bits == 20) return 48;
    return 40;
}

static inline unsigned dac_limit_osr(unsigned id, uint32_t fs, unsigned osr) {
    if (id >= DP_COUNT) return 1;
    while (osr > 1 && fs > dac_profiles[id].max_rate / osr) osr >>= 1;
    return osr;
}

static const dac_format_t dac_formats[] = {
    {DAC_I2S,  16, DSPMAX_DAC_I2S_16,       DSPMAX_DAC_I2S_16_BAL},
    {DAC_I2S,  32, DSPMAX_DAC_I2S_32,       DSPMAX_DAC_I2S_32_BAL},
    {DAC_BB,   24, DSPMAX_DAC_BURRBROWN_24, DSPMAX_DAC_BURRBROWN_24_BAL},
    {DAC_BB,   20, DSPMAX_DAC_BURRBROWN_20, DSPMAX_DAC_BURRBROWN_20_BAL},
    {DAC_BB,   18, DSPMAX_DAC_BURRBROWN_18, DSPMAX_DAC_BURRBROWN_18_BAL},
    {DAC_BB,   16, DSPMAX_DAC_BURRBROWN_16, DSPMAX_DAC_BURRBROWN_16_BAL},
    {DAC_SIM,  16, DSPMAX_DAC_TDA1541_SIM,  DSPMAX_DAC_TDA1541_SIM_BAL},
    {DAC_STAG, 16, DSPMAX_DAC_TDA1541_STAG, DSPMAX_DAC_TDA1541_STAG},
    {DAC_1540, 14, DSPMAX_DAC_TDA1540,      DSPMAX_DAC_TDA1540_BAL},
};

static inline const dac_format_t *dac_format_for(dspmax_dac_mode_t mode) {
    for (unsigned i = 0; i < sizeof(dac_formats)/sizeof(dac_formats[0]); ++i) {
        const dac_format_t *f = &dac_formats[i];
        if (mode == f->normal || mode == f->balanced) return f;
    }
    return &dac_formats[2]; /* Burr-Brown 24 */
}

static inline dspmax_dac_mode_t dac_profile_mode(unsigned id, dspmax_dac_mode_t mode) {
    // Older saved PCM1704 profiles used separate inverted outputs.
    return id == DP_PCM1704 && mode == DSPMAX_DAC_BURRBROWN_24_BAL
        ? DSPMAX_DAC_BURRBROWN_24 : mode;
}

static inline bool dac_profile_matches(unsigned id, dspmax_dac_mode_t mode) {
    return (unsigned)mode < DSPMAX_DAC_MODE_COUNT && id < DP_COUNT &&
        mode == dac_profile_mode(id, mode) &&
        (!id || dac_profiles[id].normal == dac_format_for(mode)->normal);
}

static inline uint8_t dac_bits_after_switch(dspmax_dac_mode_t mode,
                                             const dspmax_runtime_config_t *cfg,
                                             uint8_t native_bits) {
    return dac_format_for(mode) == dac_format_for(cfg->dac_mode) ? cfg->output_bits : native_bits;
}
