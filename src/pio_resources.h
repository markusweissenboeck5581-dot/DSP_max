/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#pragma once
#include "hardware/pio.h"

// Permanent owners, including when a display or receiver is inactive.
// Only the two PIO1 programs are replaced during DAC reconfiguration.
#define DSPMAX_RX_PIO pio0
#define DSPMAX_DAC_PIO pio1
#define DSPMAX_AUX_PIO pio2
enum {
    SM_I2S = 0, SM_MCLK = 1,
    SM_DAC = 0, SM_INVERSE = 1, SM_EXT_MCLK = 2,
    SM_DEM = 3, SM_LRCLK = 1, SM_OLED = 2, SM_SPDIF = 3
};
_Static_assert(((1u << SM_LRCLK) | (1u << SM_OLED) |
                (1u << SM_SPDIF)) == 14u, "PIO2 ownership conflict");
_Static_assert(SM_I2S != SM_MCLK && SM_DEM != SM_DAC && SM_DEM != SM_INVERSE &&
               SM_DEM != SM_EXT_MCLK && SM_DAC != SM_INVERSE &&
               SM_DAC != SM_EXT_MCLK && SM_INVERSE != SM_EXT_MCLK, "PIO ownership conflict");
