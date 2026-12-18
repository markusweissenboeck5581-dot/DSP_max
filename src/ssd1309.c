/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - SSD1309 128x64 I2C OLED Treiber mit integriertem 5x7-ASCII-Font
 * ============================================================================ */

#include "ssd1309.h"
#include <string.h>

/* 129 Byte/Page + 1 Addr-Byte = 1170 Bit -> ~2,93 ms @ 400 kHz (plus DMA_IRQ_0-Pause).
 * 25 ms Timeout gibt reichlich Reserve; bei fehlendem Display bricht NACK sofort ab. */
#define SSD1309_I2C_TIMEOUT_US  25000u

/* Kompakte 5x7-Font-Tabelle fuer druckbare ASCII-Zeichen 0x20 (' ') bis 0x7E ('~') */
static const uint8_t k_font5x7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /* ' ' */
    {0x00,0x00,0x5F,0x00,0x00}, /* '!' */
    {0x00,0x07,0x00,0x07,0x00}, /* '"' */
    {0x14,0x7F,0x14,0x7F,0x14}, /* '#' */
    {0x24,0x2A,0x7F,0x2A,0x12}, /* '$' */
    {0x23,0x13,0x08,0x64,0x62}, /* '%' */
    {0x36,0x49,0x55,0x22,0x50}, /* '&' */
    {0x00,0x05,0x03,0x00,0x00}, /* ''' */
    {0x00,0x1C,0x22,0x41,0x00}, /* '(' */
    {0x00,0x41,0x22,0x1C,0x00}, /* ')' */
    {0x14,0x08,0x3E,0x08,0x14}, /* '*' */
    {0x08,0x08,0x3E,0x08,0x08}, /* '+' */
    {0x00,0x50,0x30,0x00,0x00}, /* ',' */
    {0x08,0x08,0x08,0x08,0x08}, /* '-' */
    {0x00,0x60,0x60,0x00,0x00}, /* '.' */
    {0x20,0x10,0x08,0x04,0x02}, /* '/' */
    {0x3E,0x51,0x49,0x45,0x3E}, /* '0' */
    {0x00,0x42,0x7F,0x40,0x00}, /* '1' */
    {0x42,0x61,0x51,0x49,0x46}, /* '2' */
    {0x21,0x41,0x45,0x4B,0x31}, /* '3' */
    {0x18,0x14,0x12,0x7F,0x10}, /* '4' */
    {0x27,0x45,0x45,0x45,0x39}, /* '5' */
    {0x3C,0x4A,0x49,0x49,0x30}, /* '6' */
    {0x01,0x71,0x09,0x05,0x03}, /* '7' */
    {0x36,0x49,0x49,0x49,0x36}, /* '8' */
    {0x06,0x49,0x49,0x29,0x1E}, /* '9' */
    {0x00,0x36,0x36,0x00,0x00}, /* ':' */
    {0x00,0x56,0x36,0x00,0x00}, /* ';' */
    {0x08,0x14,0x22,0x41,0x00}, /* '<' */
    {0x14,0x14,0x14,0x14,0x14}, /* '=' */
    {0x00,0x41,0x22,0x14,0x08}, /* '>' */
    {0x02,0x01,0x51,0x09,0x06}, /* '?' */
    {0x32,0x49,0x79,0x41,0x3E}, /* '@' */
    {0x7E,0x11,0x11,0x11,0x7E}, /* 'A' */
    {0x7F,0x49,0x49,0x49,0x36}, /* 'B' */
    {0x3E,0x41,0x41,0x41,0x22}, /* 'C' */
    {0x7F,0x41,0x41,0x22,0x1C}, /* 'D' */
    {0x7F,0x49,0x49,0x49,0x41}, /* 'E' */
    {0x7F,0x09,0x09,0x09,0x01}, /* 'F' */
    {0x3E,0x41,0x49,0x49,0x7A}, /* 'G' */
    {0x7F,0x08,0x08,0x08,0x7F}, /* 'H' */
    {0x00,0x41,0x7F,0x41,0x00}, /* 'I' */
    {0x20,0x40,0x41,0x3F,0x01}, /* 'J' */
    {0x7F,0x08,0x14,0x22,0x41}, /* 'K' */
    {0x7F,0x40,0x40,0x40,0x40}, /* 'L' */
    {0x7F,0x02,0x0C,0x02,0x7F}, /* 'M' */
    {0x7F,0x04,0x08,0x10,0x7F}, /* 'N' */
    {0x3E,0x41,0x41,0x41,0x3E}, /* 'O' */
    {0x7F,0x09,0x09,0x09,0x06}, /* 'P' */
    {0x3E,0x41,0x51,0x21,0x5E}, /* 'Q' */
    {0x7F,0x09,0x19,0x29,0x46}, /* 'R' */
    {0x46,0x49,0x49,0x49,0x31}, /* 'S' */
    {0x01,0x01,0x7F,0x01,0x01}, /* 'T' */
    {0x3F,0x40,0x40,0x40,0x3F}, /* 'U' */
    {0x1F,0x20,0x40,0x20,0x1F}, /* 'V' */
    {0x3F,0x40,0x38,0x40,0x3F}, /* 'W' */
    {0x63,0x14,0x08,0x14,0x63}, /* 'X' */
    {0x07,0x08,0x70,0x08,0x07}, /* 'Y' */
    {0x61,0x51,0x49,0x45,0x43}, /* 'Z' */
    {0x00,0x7F,0x41,0x41,0x00}, /* '[' */
    {0x02,0x04,0x08,0x10,0x20}, /* '\' */
    {0x00,0x41,0x41,0x7F,0x00}, /* ']' */
    {0x04,0x02,0x01,0x02,0x04}, /* '^' */
    {0x40,0x40,0x40,0x40,0x40}, /* '_' */
    {0x00,0x01,0x02,0x04,0x00}, /* '`' */
    {0x20,0x54,0x54,0x54,0x78}, /* 'a' */
    {0x7F,0x48,0x44,0x44,0x38}, /* 'b' */
    {0x38,0x44,0x44,0x44,0x20}, /* 'c' */
    {0x38,0x44,0x44,0x48,0x7F}, /* 'd' */
    {0x38,0x54,0x54,0x54,0x18}, /* 'e' */
    {0x08,0x7E,0x09,0x01,0x02}, /* 'f' */
    {0x0C,0x52,0x52,0x52,0x3E}, /* 'g' */
    {0x7F,0x08,0x04,0x04,0x78}, /* 'h' */
    {0x00,0x44,0x7D,0x40,0x00}, /* 'i' */
    {0x20,0x40,0x44,0x3D,0x00}, /* 'j' */
    {0x7F,0x10,0x28,0x44,0x00}, /* 'k' */
    {0x00,0x41,0x7F,0x40,0x00}, /* 'l' */
    {0x7C,0x04,0x18,0x04,0x78}, /* 'm' */
    {0x7C,0x08,0x04,0x04,0x78}, /* 'n' */
    {0x38,0x44,0x44,0x44,0x38}, /* 'o' */
    {0x7C,0x14,0x14,0x14,0x08}, /* 'p' */
    {0x08,0x14,0x14,0x18,0x7C}, /* 'q' */
    {0x7C,0x08,0x04,0x04,0x08}, /* 'r' */
    {0x48,0x54,0x54,0x54,0x20}, /* 's' */
    {0x04,0x3F,0x44,0x40,0x20}, /* 't' */
    {0x3C,0x40,0x40,0x20,0x7C}, /* 'u' */
    {0x1C,0x20,0x40,0x20,0x1C}, /* 'v' */
    {0x3C,0x40,0x30,0x40,0x3C}, /* 'w' */
    {0x44,0x28,0x10,0x28,0x44}, /* 'x' */
    {0x0C,0x50,0x50,0x50,0x3C}, /* 'y' */
    {0x44,0x64,0x54,0x4C,0x44}, /* 'z' */
    {0x00,0x08,0x36,0x41,0x00}, /* '{' */
    {0x00,0x00,0x7F,0x00,0x00}, /* '|' */
    {0x00,0x41,0x36,0x08,0x00}, /* '}' */
    {0x08,0x04,0x08,0x10,0x08}  /* '~' */
};

static bool send_cmds(ssd1309_t *disp, const uint8_t *cmds, size_t len) {
    uint8_t buf[32];
    if (len >= sizeof(buf)) {
        return false;
    }
    buf[0] = 0x00u; /* Co=0, D/C#=0 -> Befehlsstrom */
    memcpy(&buf[1], cmds, len);
    int rc = i2c_write_timeout_us(disp->i2c, disp->addr, buf, len + 1u, false, SSD1309_I2C_TIMEOUT_US);
    return (rc == (int)(len + 1u));
}

bool ssd1309_init(ssd1309_t *disp, i2c_inst_t *i2c, uint8_t i2c_addr) {
    memset(disp, 0, sizeof(*disp));
    disp->i2c  = i2c;
    disp->addr = i2c_addr;

    /* SSD1309 Initialisierungssequenz (128x64, Page Addressing, 180-Grad Standard-Ausrichtung) */
    static const uint8_t k_init_seq[] = {
        0xFDu, 0x12u, /* SSD1309 Command Lock freigeben */
        0xAEu,        /* Display OFF */
        0xD5u, 0xA0u, /* Display Clock Divide / Oszillatorfrequenz */
        0xA8u, 0x3Fu, /* Multiplex Ratio = 64 (0x3F) */
        0xD3u, 0x00u, /* Display Offset = 0 */
        0x40u,        /* Start Line = 0 */
        0x20u, 0x02u, /* Memory Addressing Mode = Page Addressing */
        0xA1u,        /* Segment Re-map (Col 127 -> SEG0) */
        0xC8u,        /* COM Output Scan Direction (remapped) */
        0xDAu, 0x12u, /* COM Pins Hardware Config (Alternative) */
        0x81u, 0xCFu, /* Kontrast */
        0xD9u, 0x25u, /* Pre-charge Period */
        0xDBu, 0x34u, /* VCOMH Deselect Level */
        0xA4u,        /* Entire Display ON folgt RAM */
        0xA6u         /* Normal Display (nicht invertiert) */
    };
    static const uint8_t k_disp_on[] = { 0xAFu }; /* Display ON */

    disp->present = send_cmds(disp, k_init_seq, sizeof(k_init_seq));
    if (disp->present) {
        ssd1309_clear(disp);
        ssd1309_flush(disp);
        (void)send_cmds(disp, k_disp_on, sizeof(k_disp_on));
    }
    return disp->present;
}

void ssd1309_clear(ssd1309_t *disp) {
    memset(disp->fb, 0, sizeof(disp->fb));
}

void ssd1309_set_pixel(ssd1309_t *disp, uint8_t x, uint8_t y, bool on) {
    if (x >= SSD1309_WIDTH || y >= SSD1309_HEIGHT) {
        return;
    }
    uint32_t idx  = ((uint32_t)(y >> 3) * SSD1309_WIDTH) + x;
    uint8_t  mask = (uint8_t)(1u << (y & 7u));
    if (on) {
        disp->fb[idx] |= mask;
    } else {
        disp->fb[idx] &= (uint8_t)~mask;
    }
}

void ssd1309_fill_rect(ssd1309_t *disp, uint8_t x, uint8_t y, uint8_t w, uint8_t h, bool on) {
    for (uint16_t dy = 0u; dy < (uint16_t)h; ++dy) {
        const uint16_t py = (uint16_t)y + dy;
        if (py >= SSD1309_HEIGHT) {
            break;
        }
        for (uint16_t dx = 0u; dx < (uint16_t)w; ++dx) {
            const uint16_t px = (uint16_t)x + dx;
            if (px >= SSD1309_WIDTH) {
                break;
            }
            ssd1309_set_pixel(disp, (uint8_t)px, (uint8_t)py, on);
        }
    }
}

void ssd1309_draw_hline(ssd1309_t *disp, uint8_t x, uint8_t y, uint8_t w, bool on) {
    if (y >= SSD1309_HEIGHT) {
        return;
    }
    for (uint16_t dx = 0u; dx < (uint16_t)w; ++dx) {
        const uint16_t px = (uint16_t)x + dx;
        if (px >= SSD1309_WIDTH) {
            break;
        }
        ssd1309_set_pixel(disp, (uint8_t)px, y, on);
    }
}

void ssd1309_draw_str(ssd1309_t *disp, uint8_t x, uint8_t y, const char *str, bool inverted) {
    uint16_t cx = x;
    while (*str && cx < SSD1309_WIDTH) {
        unsigned char c = (unsigned char)*str++;
        if (c < 0x20u || c > 0x7Eu) {
            c = '?';
        }
        const uint8_t *glyph = k_font5x7[c - 0x20u];

        for (uint16_t col = 0u; col < 5u; ++col) {
            const uint16_t px = cx + col;
            if (px >= SSD1309_WIDTH) {
                break;
            }
            uint8_t bits = glyph[col];
            for (uint16_t row = 0u; row < 7u; ++row) {
                const uint16_t py = (uint16_t)y + row;
                if (py >= SSD1309_HEIGHT) {
                    break;
                }
                bool px_on = ((bits >> row) & 1u) != 0u;
                ssd1309_set_pixel(disp, (uint8_t)px, (uint8_t)py, inverted ? !px_on : px_on);
            }
            const uint16_t py7 = (uint16_t)y + 7u;
            if (py7 < SSD1309_HEIGHT) {
                ssd1309_set_pixel(disp, (uint8_t)px, (uint8_t)py7, inverted);
            }
        }
        /* 1-Pixel-Abstandsspalte zwischen Zeichen */
        const uint16_t gap_x = cx + 5u;
        if (gap_x < SSD1309_WIDTH) {
            for (uint16_t row = 0u; row < 8u; ++row) {
                const uint16_t py = (uint16_t)y + row;
                if (py >= SSD1309_HEIGHT) {
                    break;
                }
                ssd1309_set_pixel(disp, (uint8_t)gap_x, (uint8_t)py, inverted);
            }
        }
        cx += 6u;
    }
}

bool ssd1309_flush(ssd1309_t *disp) {
    if (!disp->present) {
        return false;
    }

    uint8_t tx[1u + SSD1309_WIDTH];
    tx[0] = 0x40u; /* Co=0, D/C#=1 -> GDDRAM-Daten */

    for (uint8_t page = 0u; page < SSD1309_PAGES; ++page) {
        const uint8_t page_cmds[3] = {
            (uint8_t)(0xB0u | page), /* Page Address */
            0x00u,                   /* Lower Column Start = 0 */
            0x10u                    /* Higher Column Start = 0 */
        };
        if (!send_cmds(disp, page_cmds, sizeof(page_cmds))) {
            return false;
        }
        memcpy(&tx[1], &disp->fb[(uint32_t)page * SSD1309_WIDTH], SSD1309_WIDTH);
        int rc = i2c_write_timeout_us(disp->i2c, disp->addr, tx, sizeof(tx),
                                      false, SSD1309_I2C_TIMEOUT_US);
        if (rc != (int)sizeof(tx)) {
            return false;
        }
    }
    return true;
}
