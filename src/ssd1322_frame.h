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

static inline void ssd1322_pack(uint16_t *dst, const oled_t *disp) {
    /* 180 degrees: reverse both the byte stream and the two pixels in
     * each byte. Keep the known-good COM mapping and centered window. */
    for (unsigned i = 0; i < OLED_FB_BYTES; ++i) {
        uint8_t pair = disp->fb[OLED_FB_BYTES - 1u - i];
        dst[i] = SSD1322_DATA((uint8_t)((pair >> 4) | (pair << 4)));
    }
}
