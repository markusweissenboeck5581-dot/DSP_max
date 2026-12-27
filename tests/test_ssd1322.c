/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#define DSPMAX_SSD1322 1
#include "ssd1322_frame.h"
#include <assert.h>
#include "oled.c"
#include "dspmax_config.h"

int main(void) {
    const uint16_t expected[] = {0x015, 0x11c, 0x15b, 0x075, 0x100, 0x13f, 0x05c};
    assert(sizeof(expected) == sizeof(ssd1322_window));
    for (unsigned i = 0; i < 7; ++i)
        assert(ssd1322_window[i] == expected[i] * 128u);

    dspmax_runtime_config_t cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
    assert(!cfg.vol_pot_enabled);
    assert(OLED_WIDTH == 256 && OLED_HEIGHT == 64);
    oled_t panel = {0};
    const unsigned indices[] = {0, 1023, 1024, 8191};
    for (unsigned i = 0; i < 4; ++i)
        oled_fill_rect(&panel, 2 * (indices[i] % 128), indices[i] / 128, 2, 1, true);
    uint16_t frame[8192] = {0};
    ssd1322_pack(frame, &panel);
    for (unsigned i = 0; i < 8192; ++i) {
        bool on = i == 0 || i == 1023 || i == 1024 || i == 8191;
        assert(frame[8191u - i] == (on ? 0xff80u : 0x8000u));
    }
    /* Asymmetric pixel in every row, including both sides of page boundaries. */
    oled_t diagonal = {0};
    for (unsigned y = 0; y < 64; ++y)
        oled_fill_rect(&diagonal, 2*y, y, 2, 1, true);
    ssd1322_pack(frame, &diagonal);
    for (unsigned row = 0; row < 64; ++row) {
        for (unsigned col = 0; col < 128; ++col)
            assert(frame[row * 128 + col] == (col == 64 + row ? 0xff80u : 0x8000u));
    }
    oled_clear(&panel);
    oled_gray_pixel(&panel, 0, 0, 3);
    oled_gray_pixel(&panel, 1, 0, 12);
    oled_set_pixel(&panel, 255, 63, true);
    oled_set_pixel(&panel, 256, 63, true);
    oled_set_pixel(&panel, 255, 64, true);
    ssd1322_pack(frame, &panel);
    assert(frame[8191] == SSD1322_DATA(0xc3));
    assert(frame[0] == SSD1322_DATA(0xf0));
    for (unsigned i = 1; i < 8191; ++i) assert(frame[i] == 0x8000u);

    oled_clear(&panel);
    oled_draw_hline(&panel, 0, 63, OLED_WIDTH, true);
    for (unsigned i = 0; i < 128; ++i) assert(panel.fb[63*128+i] == 0xff);
    oled_draw_str(&panel, 250, 0, "0X", false);
    assert(panel.fb[125] == 0x0f && panel.fb[126] == 0xff && panel.fb[127] == 0);
    oled_draw_str(&panel, 255, 63, "0", false);
    assert(panel.fb[8191] == 0xf0);
    return 0;
}
