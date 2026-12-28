/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_FILTER_PROFILES_H
#define DSPMAX_FILTER_PROFILES_H

#include "dspmax_config.h"
#include <stddef.h>

/* Menu positions are independent of the IDs stored in existing flash records. */
typedef struct {
    dspmax_filter_mode_t id;
    const char *command;
    const char *label;
} filter_profile_t;

static const filter_profile_t filter_profiles[] = {
    {DSPMAX_FILTER_SHARP,     "reference",  "Reference"},
    {DSPMAX_FILTER_MIN_SHARP, "audiophile", "Audiophile"},
    {DSPMAX_FILTER_LEGACY,    "legacy",     "Legacy"}
};
#define FILTER_PROFILE_COUNT (sizeof(filter_profiles) / sizeof(filter_profiles[0]))

static inline const char *filter_legacy_chip_name(dspmax_dac_mode_t dac) {
    if (dac == DSPMAX_DAC_TDA1540 || dac == DSPMAX_DAC_TDA1540_BAL) {
        return "SAA7030";
    }
    if (dac == DSPMAX_DAC_TDA1541_SIM ||
        dac == DSPMAX_DAC_TDA1541_SIM_BAL ||
        dac == DSPMAX_DAC_TDA1541_STAG) {
        return "SAA7220";
    }
    return "SM5847";
}

static inline const filter_profile_t *filter_profile(dspmax_filter_mode_t id) {
    for (size_t i = 0; i < FILTER_PROFILE_COUNT; ++i)
        if (filter_profiles[i].id == id) return &filter_profiles[i];
    return NULL;
}

/* Keep the stored OSR and unrelated settings, except legacy NOS which must
 * bypass interpolation at 1x. Migration stays in RAM until explicit save. */
static inline void filter_restore(dspmax_runtime_config_t *cfg) {
    if (filter_profile(cfg->filter_mode)) return;
    if (cfg->filter_mode == DSPMAX_FILTER_NOS) cfg->osr_factor = DSPMAX_OSR_1X;
    cfg->filter_mode = DSPMAX_FILTER_SHARP;
}
#endif
