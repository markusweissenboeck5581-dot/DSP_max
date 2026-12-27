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

/* Logical monochrome canvas shared by both panel drivers. */
#define OLED_WIDTH   128u
#define OLED_HEIGHT  64u
#define OLED_PAGES   (OLED_HEIGHT / 8u)

typedef struct {
#ifndef DSPMAX_SSD1322
    i2c_inst_t *i2c;
    uint8_t     addr;
#endif
    bool        present; /* SPI reports local readiness only. */
    uint8_t     fb[OLED_PAGES * OLED_WIDTH];
} oled_t;

bool oled_init(oled_t *disp);

/* Zeichenoperationen im lokalen Framebuffer */
void oled_clear(oled_t *disp);
void oled_set_pixel(oled_t *disp, uint8_t x, uint8_t y, bool on);
void oled_fill_rect(oled_t *disp, uint8_t x, uint8_t y, uint8_t w, uint8_t h, bool on);
void oled_draw_hline(oled_t *disp, uint8_t x, uint8_t y, uint8_t w, bool on);

/* Zeichnet ASCII-String mit integriertem 5x7-Font (6x8 Raster -> max. 21 Zeichen/Zeile) */
void oled_draw_str(oled_t *disp, uint8_t x, uint8_t y, const char *str, bool inverted);

/* Uebertraegt den kompletten Framebuffer ans Display */
bool oled_flush(oled_t *disp);

#endif /* DSPMAX_OLED_H */
