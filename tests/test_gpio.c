/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include "dspmax_config.h"
#include <assert.h>

int main(void) {
    /* Pico 2 header order, skipping power, RUN, ground and board-only pins. */
    const unsigned pins[] = {
        DSPMAX_UART_TX_PIN, DSPMAX_UART_RX_PIN, DSPMAX_SPDIF_IN_PIN,
        DSPMAX_I2S_IN_DATA_PIN, DSPMAX_I2S_IN_BCK_PIN, DSPMAX_I2S_IN_LRCLK_PIN,
        DSPMAX_DAC_OUT_DOL_PIN, DSPMAX_DAC_OUT_DOR_PIN,
        DSPMAX_DAC_OUT_DOL_N_PIN, DSPMAX_DAC_OUT_DOR_N_PIN,
        DSPMAX_DEM_OUT1_PIN, DSPMAX_DEM_OUT2_PIN, DSPMAX_MUTE_RELAY_PIN,
        DSPMAX_MCLK_OUT_PIN, DSPMAX_DAC_OUT_BCKO_PIN, DSPMAX_DAC_OUT_WCKO_PIN,
#ifdef DSPMAX_SSD1322
        DSPMAX_OLED_DATA_PIN, DSPMAX_OLED_CLK_PIN, DSPMAX_OLED_RESET_PIN,
#else
        DSPMAX_I2C_SDA_PIN, DSPMAX_I2C_SCL_PIN, 18u, /* spare */
#endif
        DSPMAX_TCXO_44K_OE_PIN, DSPMAX_EXT_MCLK_GPIN0_PIN, DSPMAX_TCXO_48K_OE_PIN,
        DSPMAX_ENC_BTN_PIN, DSPMAX_ENC_A_PIN, DSPMAX_ENC_B_PIN, DSPMAX_VOL_POT_PIN
    };
    assert(sizeof(pins) / sizeof(*pins) == 26u);
    for (unsigned i = 0; i < 26; ++i)
        assert(pins[i] == (i < 23 ? i : i + 3));
    assert(DSPMAX_VOL_POT_ADC_CH == 2u);
    return 0;
}
