/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "dspmax_config.h"
#include "ssd1322_frame.h"

static oled_t panel;
volatile uint32_t oled_test_frames;

/* Same PIO2 SM2 as the display driver. Only write after DMA has drained. */
static void word(uint16_t value) {
    pio_sm_put_blocking(pio2, 2, (uint32_t)value << 16);
}

static void band(unsigned first, unsigned last) {
    word(SSD1322_CMD(0x15));
    word(SSD1322_DATA(30));
    word(SSD1322_DATA(89));
    word(SSD1322_CMD(0x75));
    /* Direct writes bypass the rotated framebuffer. Mirror the row window
     * and send each symmetric 240-pixel band from right to left. */
    word(SSD1322_DATA(63u - last));
    word(SSD1322_DATA(63u - first));
    word(SSD1322_CMD(0x5c));
}

int main(void) {
    gpio_init(DSPMAX_MUTE_RELAY_PIN);
    gpio_put(DSPMAX_MUTE_RELAY_PIN, false);
    gpio_set_dir(DSPMAX_MUTE_RELAY_PIN, GPIO_OUT);
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    oled_init(&panel);
    oled_draw_hline(&panel, 0, 0, OLED_WIDTH, true);
    oled_draw_hline(&panel, 0, 63, OLED_WIDTH, true);
    oled_fill_rect(&panel, 0, 0, 1, 64, true);
    oled_fill_rect(&panel, OLED_WIDTH - 1u, 0, 1, 64, true);
    oled_draw_str(&panel, 80, 6, "DSPMax   SSD1322", false);
    oled_draw_str(&panel, 80, 19, "256x64  3SPI  9b", false);
    oled_flush(&panel);
    sleep_ms(60);
    band(32, 47);
    for (unsigned y = 0; y < 16; ++y)
        for (unsigned x = 120; x-- > 0;)
            word(SSD1322_DATA((x * 16 / 120) * 17));

    while (true) {
        unsigned pos = oled_test_frames % 120;
        band(53, 57);
        for (unsigned y = 0; y < 5; ++y)
            for (unsigned x = 120; x-- > 0;)
                word(SSD1322_DATA((120 + x - pos) % 120 < 8 ? 255 : 0));
        gpio_put(PICO_DEFAULT_LED_PIN, (oled_test_frames / 10) & 1u);
        ++oled_test_frames;
        sleep_ms(50);
    }
}
