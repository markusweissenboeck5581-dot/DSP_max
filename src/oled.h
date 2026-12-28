/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_OLED_H
#define DSPMAX_OLED_H

#include <stdint.h>
#include <stdbool.h>
#ifdef DSPMAX_SSD1322
#define OLED_READY "SSD1322 3SPI (TX only)"
#else
#include "hardware/i2c.h"
#define OLED_READY "SSD1309 OK (0x3C)"
#endif

#ifdef DSPMAX_SSD1322
#define OLED_WIDTH   256u
#define OLED_FB_BYTES (OLED_WIDTH * OLED_HEIGHT / 2u)
#else
#define OLED_WIDTH   128u
#define OLED_FB_BYTES (OLED_WIDTH * OLED_PAGES)
#endif
#define OLED_HEIGHT  64u
#define OLED_PAGES   (OLED_HEIGHT / 8u)

typedef struct {
#ifndef DSPMAX_SSD1322
    i2c_inst_t *i2c;
    uint8_t     addr;
#endif
    bool        present; /* SPI reports local readiness only. */
    int8_t      shift_x; /* Burn-In-Schutz: horizontaler Pixel-Shift (-2..+2) */
    int8_t      shift_y; /* Burn-In-Schutz: vertikaler Pixel-Shift (-1..+1) */
    uint8_t     fb[OLED_FB_BYTES];
} oled_t;

bool oled_init(oled_t *disp);

/* Hardware-Helligkeit (5..100 %) und 2D-Pixel-Shift (Burn-In-Schutz) */
void oled_set_brightness(oled_t *disp, uint8_t pct);
void oled_set_pixel_shift(oled_t *disp, int8_t dx, int8_t dy);

/* Zeichenoperationen im lokalen Framebuffer */
void oled_clear(oled_t *disp);
void oled_set_pixel(oled_t *disp, uint16_t x, uint8_t y, bool on);
void oled_fill_rect(oled_t *disp, uint16_t x, uint8_t y, uint16_t w, uint8_t h, bool on);
void oled_draw_hline(oled_t *disp, uint16_t x, uint8_t y, uint16_t w, bool on);

/* 5x7 in a 6x8 cell. Gray levels 0..15, monochrome maps nonzero to on. */
void oled_gray_pixel(oled_t *disp, uint16_t x, uint8_t y, uint8_t level);
void oled_text(oled_t *disp, uint16_t x, uint8_t y, const char *str, uint8_t fg, uint8_t bg);
void oled_draw_str(oled_t *disp, uint16_t x, uint8_t y, const char *str, bool inverted);

/* Uebertraegt den kompletten Framebuffer ans Display */
bool oled_flush(oled_t *disp);

#endif /* DSPMAX_OLED_H */
