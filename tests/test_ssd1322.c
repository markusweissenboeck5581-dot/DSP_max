/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#define DSPMAX_SSD1322 1
#include "ssd1322_frame.h"
#include <assert.h>

int main(void) {
    const uint16_t expected[] = {0x015, 0x11c, 0x15b, 0x075, 0x100, 0x13f, 0x05c};
    assert(sizeof(expected) == sizeof(ssd1322_window));
    for (unsigned i = 0; i < 7; ++i)
        assert(ssd1322_window[i] == expected[i] * 128u);

    oled_t panel = {0};
    panel.fb[0] = 1;
    panel.fb[127] = 0x80;
    panel.fb[128] = 1;
    panel.fb[1023] = 0x80;
    uint16_t frame[8192] = {0};
    ssd1322_pack(frame, &panel);
    for (unsigned i = 0; i < 8192; ++i) {
        bool on = i == 0 || i == 1023 || i == 1024 || i == 8191;
        assert(frame[i] == (on ? 0xff80u : 0x8000u));
    }
    return 0;
}
