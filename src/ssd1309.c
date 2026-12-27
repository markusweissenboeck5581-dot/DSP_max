/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include "oled.h"
#include "dspmax_config.h"
#include <string.h>

/* 129 Byte/Page + 1 Addr-Byte = 1170 Bit -> ~2,93 ms @ 400 kHz (plus DMA_IRQ_0-Pause).
 * 25 ms Timeout gibt reichlich Reserve; bei fehlendem Display bricht NACK sofort ab. */
#define SSD1309_I2C_TIMEOUT_US  25000u

static bool send_cmds(oled_t *disp, const uint8_t *cmds, size_t len) {
    uint8_t buf[32];
    if (len >= sizeof(buf)) {
        return false;
    }
    buf[0] = 0x00u; /* Co=0, D/C#=0 -> Befehlsstrom */
    memcpy(&buf[1], cmds, len);
    int rc = i2c_write_timeout_us(disp->i2c, disp->addr, buf, len + 1u, false, SSD1309_I2C_TIMEOUT_US);
    return (rc == (int)(len + 1u));
}

bool oled_init(oled_t *disp) {
    i2c_inst_t *i2c = DSPMAX_I2C_PORT;
    const uint8_t i2c_addr = DSPMAX_OLED_I2C_ADDR;
    memset(disp, 0, sizeof(*disp));
    disp->i2c  = i2c;
    disp->addr = i2c_addr;

    /* OLED Initialisierungssequenz (128x64, Page Addressing, 180-Grad Standard-Ausrichtung) */
    static const uint8_t k_init_seq[] = {
        0xFDu, 0x12u, /* OLED Command Lock freigeben */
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
        oled_clear(disp);
        oled_flush(disp);
        (void)send_cmds(disp, k_disp_on, sizeof(k_disp_on));
    }
    return disp->present;
}

bool oled_flush(oled_t *disp) {
    if (!disp->present) {
        return false;
    }

    uint8_t tx[1u + OLED_WIDTH];
    tx[0] = 0x40u; /* Co=0, D/C#=1 -> GDDRAM-Daten */

    for (uint8_t page = 0u; page < OLED_PAGES; ++page) {
        const uint8_t page_cmds[3] = {
            (uint8_t)(0xB0u | page), /* Page Address */
            0x00u,                   /* Lower Column Start = 0 */
            0x10u                    /* Higher Column Start = 0 */
        };
        if (!send_cmds(disp, page_cmds, sizeof(page_cmds))) {
            return false;
        }
        memcpy(&tx[1], &disp->fb[(uint32_t)page * OLED_WIDTH], OLED_WIDTH);
        int rc = i2c_write_timeout_us(disp->i2c, disp->addr, tx, sizeof(tx),
                                      false, SSD1309_I2C_TIMEOUT_US);
        if (rc != (int)sizeof(tx)) {
            return false;
        }
    }
    return true;
}
