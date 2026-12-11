/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_SSD1309_H
#define DSPMAX_SSD1309_H

#include <stdint.h>
#include <stdbool.h>
#include "hardware/i2c.h"

/* ============================================================================
 * DSPMax - SSD1309 128x64 I2C OLED Treiber (nicht-blockierend mit Timeout)
 *
 * Framebuffer: 128 x 64 Pixel = 8 Pages x 128 Byte = 1024 Byte SRAM.
 * Nutzt i2c_write_timeout_us(), damit ein nicht angeschlossenes Display
 * weder main() blockiert noch die Audio-DMA-Interrupts stoert.
 * ============================================================================ */

#define SSD1309_WIDTH   128u
#define SSD1309_HEIGHT  64u
#define SSD1309_PAGES   (SSD1309_HEIGHT / 8u)

typedef struct {
    i2c_inst_t *i2c;
    uint8_t     addr;
    bool        present;
    uint8_t     fb[SSD1309_PAGES * SSD1309_WIDTH];
} ssd1309_t;

/* Initialisiert SSD1309 ueber I2C. Gibt true zurueck, falls Display antwortet. */
bool ssd1309_init(ssd1309_t *disp, i2c_inst_t *i2c, uint8_t i2c_addr);

/* Zeichenoperationen im lokalen Framebuffer */
void ssd1309_clear(ssd1309_t *disp);
void ssd1309_set_pixel(ssd1309_t *disp, uint8_t x, uint8_t y, bool on);
void ssd1309_fill_rect(ssd1309_t *disp, uint8_t x, uint8_t y, uint8_t w, uint8_t h, bool on);
void ssd1309_draw_hline(ssd1309_t *disp, uint8_t x, uint8_t y, uint8_t w, bool on);

/* Zeichnet ASCII-String mit integriertem 5x7-Font (6x8 Raster -> max. 21 Zeichen/Zeile) */
void ssd1309_draw_str(ssd1309_t *disp, uint8_t x, uint8_t y, const char *str, bool inverted);

/* Uebertraegt den kompletten Framebuffer per I2C ans Display (mit Timeout-Schutz) */
bool ssd1309_flush(ssd1309_t *disp);

#endif /* DSPMAX_SSD1309_H */
