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

static inline uint8_t dac_bits_after_switch(dspmax_dac_mode_t mode,
                                             const dspmax_runtime_config_t *cfg,
                                             uint8_t native_bits) {
    return dac_format_for(mode) == dac_format_for(cfg->dac_mode) ? cfg->output_bits : native_bits;
}
