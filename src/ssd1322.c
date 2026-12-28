/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include "ssd1322_frame.h"
#include "dspmax_config.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "oled_spi.pio.h"
#include "pico/stdlib.h"

#include "pio_resources.h"

enum { SCLK_HZ = 5000000 };
static int channel;
static uint16_t pixels[OLED_FB_BYTES];

static void send_words(const uint16_t *words, size_t count) {
    for (size_t i = 0; i < count; ++i)
        pio_sm_put_blocking(DSPMAX_AUX_PIO, SM_OLED, (uint32_t)words[i] << 16);
}

bool oled_flush(oled_t *disp) {
    if (!disp->present) return false;
    /* Only serialize back-to-back redraws. FIFO order preserves framing
     * even if the last words of the previous image are still shifting. */
    dma_channel_wait_for_finish_blocking(channel);
    ssd1322_pack(pixels, disp);
    send_words(ssd1322_window, count_of(ssd1322_window));
    dma_channel_transfer_from_buffer_now(channel, pixels, count_of(pixels));
    return true;
}

void oled_set_brightness(oled_t *disp, uint8_t pct) {
    if (!disp || !disp->present) return;
    if (pct > 100u) pct = 100u;
    if (pct < 5u)   pct = 5u;
    dma_channel_wait_for_finish_blocking(channel);
    uint8_t master   = (uint8_t)((pct * 15u + 50u) / 100u);
    if (master < 1u) master = 1u;
    uint8_t contrast = (uint8_t)(24u + (pct * 231u) / 100u);
    const uint16_t cmds[4] = {
        SSD1322_CMD(0xc1), SSD1322_DATA(contrast),
        SSD1322_CMD(0xc7), SSD1322_DATA(master)
    };
    send_words(cmds, count_of(cmds));
}

void oled_set_pixel_shift(oled_t *disp, int8_t dx, int8_t dy) {
    if (!disp) return;
    if (dx < -2) dx = -2;
    if (dx >  2) dx =  2;
    if (dy < -1) dy = -1;
    if (dy >  1) dy =  1;
    disp->shift_x = dx;
    disp->shift_y = dy;
}

bool oled_init(oled_t *disp) {
    gpio_init(DSPMAX_OLED_RESET_PIN);
    gpio_put(DSPMAX_OLED_RESET_PIN, false);
    gpio_set_dir(DSPMAX_OLED_RESET_PIN, GPIO_OUT);

    if (pio_sm_is_claimed(DSPMAX_AUX_PIO, SM_OLED)) return false;
    const int offset = pio_add_program(DSPMAX_AUX_PIO, &oled_spi_program);
    if (offset < 0) return false;
    pio_sm_claim(DSPMAX_AUX_PIO, SM_OLED);
    pio_sm_config sm = oled_spi_program_get_default_config(offset);
    sm_config_set_out_pins(&sm, DSPMAX_OLED_DATA_PIN, 1);
    sm_config_set_sideset_pins(&sm, DSPMAX_OLED_CLK_PIN);
    sm_config_set_out_shift(&sm, false, true, 9);
    sm_config_set_fifo_join(&sm, PIO_FIFO_JOIN_TX);
    sm_config_set_clkdiv(&sm, (float)clock_get_hz(clk_sys) / (2 * SCLK_HZ));
    pio_gpio_init(DSPMAX_AUX_PIO, DSPMAX_OLED_DATA_PIN);
    pio_gpio_init(DSPMAX_AUX_PIO, DSPMAX_OLED_CLK_PIN);
    pio_sm_set_consecutive_pindirs(DSPMAX_AUX_PIO, SM_OLED, DSPMAX_OLED_DATA_PIN, 1, true);
    pio_sm_set_consecutive_pindirs(DSPMAX_AUX_PIO, SM_OLED, DSPMAX_OLED_CLK_PIN, 1, true);
    if (pio_sm_init(DSPMAX_AUX_PIO, SM_OLED, offset, &sm) != PICO_OK) {
        pio_sm_unclaim(DSPMAX_AUX_PIO, SM_OLED);
        pio_remove_program(DSPMAX_AUX_PIO, &oled_spi_program, offset);
        return false;
    }
    pio_sm_set_enabled(DSPMAX_AUX_PIO, SM_OLED, true);

    channel = dma_claim_unused_channel(true);
    dma_channel_config cfg = dma_channel_get_default_config(channel);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_16);
    channel_config_set_dreq(&cfg, pio_get_dreq(DSPMAX_AUX_PIO, SM_OLED, true));
    dma_channel_configure(channel, &cfg, &DSPMAX_AUX_PIO->txf[SM_OLED], pixels, 0, false);

    sleep_ms(10);
    gpio_put(DSPMAX_OLED_RESET_PIN, true);
    sleep_ms(10);
    static const uint16_t init[] = {
        SSD1322_CMD(0xfd), SSD1322_DATA(0x12), /* unlock */
        SSD1322_CMD(0xae),                     /* display off */
        SSD1322_CMD(0xb3), SSD1322_DATA(0x91),
        SSD1322_CMD(0xca), SSD1322_DATA(63),
        SSD1322_CMD(0xa2), SSD1322_DATA(0),
        SSD1322_CMD(0xa1), SSD1322_DATA(0),
        SSD1322_CMD(0xa0), SSD1322_DATA(0x14), SSD1322_DATA(0x11),
        SSD1322_CMD(0xab), SSD1322_DATA(1),
        SSD1322_CMD(0xb4), SSD1322_DATA(0xa0), SSD1322_DATA(0xfd),
        SSD1322_CMD(0xc1), SSD1322_DATA(0x80),
        SSD1322_CMD(0xc7), SSD1322_DATA(0x0f),
        SSD1322_CMD(0xb9),                     /* default grayscale */
        SSD1322_CMD(0xb1), SSD1322_DATA(0xe2),
        SSD1322_CMD(0xd1), SSD1322_DATA(0x82), SSD1322_DATA(0x20),
        SSD1322_CMD(0xbb), SSD1322_DATA(0x1f),
        SSD1322_CMD(0xb6), SSD1322_DATA(8),
        SSD1322_CMD(0xbe), SSD1322_DATA(7),
        SSD1322_CMD(0xa6)
    };
    send_words(init, count_of(init));
    disp->present = true; /* Write-only bus, no panel acknowledgement. */
    oled_clear(disp);
    oled_flush(disp);
    dma_channel_wait_for_finish_blocking(channel);
    pio_sm_put_blocking(DSPMAX_AUX_PIO, SM_OLED, (uint32_t)SSD1322_CMD(0xaf) << 16);
    return true;
}
