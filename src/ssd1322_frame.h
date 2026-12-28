/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#pragma once
#include "oled.h"

/* Left-align D/C + byte in a halfword. Narrow RP2350 FIFO writes
 * replicate the halfword across both halves of the 32-bit bus. */
#define SSD1322_CMD(v)  ((uint16_t)((v) << 7))
#define SSD1322_DATA(v) ((uint16_t)(0x8000u | SSD1322_CMD(v)))

/* Centered 256x64 glass, four physical pixels per column address. */
static const uint16_t ssd1322_window[] = {
    SSD1322_CMD(0x15), SSD1322_DATA(28), SSD1322_DATA(91),
    SSD1322_CMD(0x75), SSD1322_DATA(0), SSD1322_DATA(63),
    SSD1322_CMD(0x5c)
};

static inline uint8_t ssd1322_fb_get_px(const oled_t *disp, int x, int y) {
    if (x < 0 || x >= (int)OLED_WIDTH || y < 0 || y >= (int)OLED_HEIGHT) {
        return 0u;
    }
    uint8_t pair = disp->fb[((unsigned)y * OLED_WIDTH + (unsigned)x) / 2u];
    return (x & 1) ? (uint8_t)(pair & 0x0Fu) : (uint8_t)(pair >> 4);
}

static inline void ssd1322_pack(uint16_t *dst, const oled_t *disp) {
    /* 180 degrees: reverse both the byte stream and the two pixels in
     * each byte. Keep the known-good COM mapping and centered window. */
    if (disp->shift_x == 0 && disp->shift_y == 0) {
        for (unsigned i = 0; i < OLED_FB_BYTES; ++i) {
            uint8_t pair = disp->fb[OLED_FB_BYTES - 1u - i];
            dst[i] = SSD1322_DATA((uint8_t)((pair >> 4) | (pair << 4)));
        }
        return;
    }
    const int dx = disp->shift_x;
    const int dy = disp->shift_y;
    for (unsigned y = 0; y < OLED_HEIGHT; ++y) {
        const int src_y = (int)(OLED_HEIGHT - 1u - y) - dy;
        for (unsigned x2 = 0; x2 < OLED_WIDTH / 2u; ++x2) {
            const int dst_x_hi = (int)(OLED_WIDTH - 1u - (x2 * 2u));
            const int dst_x_lo = dst_x_hi - 1;
            const uint8_t hi = ssd1322_fb_get_px(disp, dst_x_hi - dx, src_y);
            const uint8_t lo = ssd1322_fb_get_px(disp, dst_x_lo - dx, src_y);
            dst[y * (OLED_WIDTH / 2u) + x2] = SSD1322_DATA((uint8_t)((hi << 4) | lo));
        }
    }
}
