/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - Persistente Flash-Konfiguration (letzter 4-KB-Sektor, CRC32)
 *
 * Flash-Zugriff ohne multicore_lockout (dessen FIFO-IRQ kollidiert mit der
 * Core0->Core1-Jobuebergabe ueber die SIO-FIFO). Stattdessen gilt:
 *   - Core 1 fuehrt ausschliesslich RAM-Code aus und wird nur ueber den
 *     DMA_IRQ_0 von Core 0 geweckt.
 *   - Waehrend Erase/Program sind die Interrupts auf Core 0 gesperrt
 *     -> Core 1 verharrt in seiner RAM-residenten FIFO-Warteschleife.
 *   - Aufrufer klammert zur Laufzeit mit audio_engine_flash_guard()
 *     (Relais aus + Soft-Mute), damit der kurze Audio-Stillstand unhoerbar bleibt.
 * ============================================================================ */

#include "config_store.h"
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/flash.h"
#include "hardware/sync.h"

#define CONFIG_STORE_MAGIC    0x44535031u /* "DSP1" */
#define CONFIG_STORE_VERSION  1u
#define CONFIG_FLASH_OFFSET   (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)

typedef struct {
    uint32_t                magic;
    uint32_t                version;
    uint32_t                blob_size;  /* sizeof(config_blob_t) -> erkennt Layout-Aenderungen */
    dspmax_runtime_config_t cfg;
    volume_pot_cal_t        pot_cal;
    uint32_t                crc32;
} config_blob_t;

_Static_assert(sizeof(config_blob_t) <= FLASH_PAGE_SIZE, "config_blob_t passt nicht in eine Flash-Page");

static uint32_t calc_crc32(const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc     = 0xFFFFFFFFu;
    for (size_t i = 0u; i < len; ++i) {
        crc ^= (uint32_t)p[i];
        for (uint32_t b = 0u; b < 8u; ++b) {
            crc = (crc & 1u) ? ((crc >> 1u) ^ 0xEDB88320u) : (crc >> 1u);
        }
    }
    return ~crc;
}

/* Erase (+ optional Program) mit gesperrten Core-0-Interrupts; SDK-Routinen liegen im RAM */
static void flash_write_sector(const uint8_t *page_or_null) {
    const uint32_t irq = save_and_disable_interrupts();
    flash_range_erase(CONFIG_FLASH_OFFSET, FLASH_SECTOR_SIZE);
    if (page_or_null) {
        flash_range_program(CONFIG_FLASH_OFFSET, page_or_null, FLASH_PAGE_SIZE);
    }
    restore_interrupts(irq);
}

bool config_store_load(dspmax_runtime_config_t *cfg, volume_pot_cal_t *pot_cal) {
    if (!cfg || !pot_cal) {
        return false;
    }
    const config_blob_t *stored = (const config_blob_t *)(XIP_BASE + CONFIG_FLASH_OFFSET);
    if (stored->magic != CONFIG_STORE_MAGIC ||
        stored->version != CONFIG_STORE_VERSION ||
        stored->blob_size != (uint32_t)sizeof(config_blob_t)) {
        return false;
    }
    const uint32_t expected = calc_crc32(stored, sizeof(config_blob_t) - sizeof(uint32_t));
    if (stored->crc32 != expected) {
        return false;
    }

    /* Grundplausibilitaet gegen korrupte Werte (Feinvalidierung in audio_engine_init) */
    if (stored->cfg.sample_rate_hz < 44100u || stored->cfg.sample_rate_hz > 192000u) {
        return false;
    }
    if (!isfinite(stored->pot_cal.min_raw) || !isfinite(stored->pot_cal.max_raw) ||
        !isfinite(stored->pot_cal.gamma) ||
        (stored->pot_cal.max_raw - stored->pot_cal.min_raw) < 256.0f) {
        return false;
    }

    *cfg     = stored->cfg;
    *pot_cal = stored->pot_cal;
    return true;
}

bool config_store_save(const dspmax_runtime_config_t *cfg, const volume_pot_cal_t *pot_cal) {
    if (!cfg || !pot_cal) {
        return false;
    }
    static uint8_t page[FLASH_PAGE_SIZE];
    memset(page, 0xFF, sizeof(page));

    config_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic     = CONFIG_STORE_MAGIC;
    blob.version   = CONFIG_STORE_VERSION;
    blob.blob_size = (uint32_t)sizeof(config_blob_t);
    blob.cfg       = *cfg;
    blob.pot_cal   = *pot_cal;
    blob.crc32     = calc_crc32(&blob, sizeof(config_blob_t) - sizeof(uint32_t));
    memcpy(page, &blob, sizeof(blob));

    flash_write_sector(page);

    /* Read-Back-Verifikation ueber XIP */
    return (memcmp((const void *)(XIP_BASE + CONFIG_FLASH_OFFSET), &blob, sizeof(blob)) == 0);
}

bool config_store_factory_reset(void) {
    flash_write_sector(NULL);
    const config_blob_t *stored = (const config_blob_t *)(XIP_BASE + CONFIG_FLASH_OFFSET);
    return (stored->magic == 0xFFFFFFFFu);
}
