/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - Persistente Flash-Konfiguration (letzter 4-KB-Sektor, CRC32)
 *
 * Vor dem Core-1-Start ist der Boot-Reset direkt moeglich.
 * Zur Laufzeit stoppt audio_engine_flash_guard(true) die TX-IRQs.
 * Nur bei Erfolg schreiben: Core 1 hat seinen Auftrag abgeschlossen
 * und wartet im SRAM auf den naechsten Auftrag (WFE).
 * Den Guard auch bei Abbruch mit audio_engine_flash_guard(false) beenden.
 * ============================================================================ */

#include "config_store.h"
#include <stddef.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/flash.h"
#include "hardware/sync.h"
#ifdef PICO_RP2350
#include "hardware/structs/clocks.h"
#include "hardware/structs/qmi.h"
#include "hardware/watchdog.h"
#endif

#define CONFIG_STORE_MAGIC    0x44535031u /* "DSP1" */
#define CONFIG_STORE_VERSION  5u

/* V2 nutzt das bisherige Fuellbyte vor dem 16-Bit-Dim-Timeout. */
_Static_assert(offsetof(dspmax_runtime_config_t, oled_dim_timeout_s) ==
               offsetof(dspmax_runtime_config_t, oled_brightness) + 2u, "V1 display layout");

#if defined(__arm__)
_Static_assert(sizeof(dspmax_runtime_config_t) == 40 &&
               offsetof(dspmax_runtime_config_t, fifo_target_frames) == 16 &&
               offsetof(dspmax_runtime_config_t, mclk_out_enabled) == 14 &&
               offsetof(dspmax_runtime_config_t, latency_profile) == 39, "V2 ARM layout");
#endif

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

/* Erase (+ optional Program) aus dem SRAM mit gesperrten Core-0-Interrupts.
 * RP2350 BootROM erwartet bei flash_range_erase/program clk_sys <= 150 MHz:
 * clk_sys fuer die Flash-Operation kurz auf clk_ref (12 MHz) umschalten,
 * QMI->m[0].timing (Teiler /7) wiederherstellen und dann zurueck auf PLL_SYS! */
static void __not_in_flash_func(flash_write_sector)(const uint8_t *page_or_null) {
    const uint32_t irq = save_and_disable_interrupts();
#ifdef PICO_RP2350
    watchdog_update();
    const uint32_t qmi_timing = qmi_hw->m[0].timing;
    const uint32_t clk_ctrl   = clocks_hw->clk[clk_sys].ctrl;
    hw_clear_bits(&clocks_hw->clk[clk_sys].ctrl, CLOCKS_CLK_SYS_CTRL_SRC_BITS);
    while (!(clocks_hw->clk[clk_sys].selected & 1u)) {
        tight_loop_contents();
    }
#endif
    flash_range_erase(CONFIG_FLASH_OFFSET, FLASH_SECTOR_SIZE);
    if (page_or_null) {
        flash_range_program(CONFIG_FLASH_OFFSET, page_or_null, FLASH_PAGE_SIZE);
    }
#ifdef PICO_RP2350
    qmi_hw->m[0].timing = qmi_timing;
    if (clk_ctrl & CLOCKS_CLK_SYS_CTRL_SRC_BITS) {
        hw_set_bits(&clocks_hw->clk[clk_sys].ctrl, CLOCKS_CLK_SYS_CTRL_SRC_BITS);
        while (!(clocks_hw->clk[clk_sys].selected & 2u)) {
            tight_loop_contents();
        }
    }
    watchdog_update();
#endif
    restore_interrupts(irq);
}

uint32_t config_store_load(dspmax_runtime_config_t *cfg, volume_pot_cal_t *pot_cal) {
    if (!cfg || !pot_cal) {
        return 0u;
    }
    const config_blob_t *stored = (const config_blob_t *)(XIP_BASE + CONFIG_FLASH_OFFSET);
    if (stored->magic != CONFIG_STORE_MAGIC ||
        (stored->version < 1u || stored->version > CONFIG_STORE_VERSION) ||
        stored->blob_size != (uint32_t)sizeof(config_blob_t)) {
        return 0u;
    }
    const uint32_t expected = calc_crc32(stored, sizeof(config_blob_t) - sizeof(uint32_t));
    if (stored->crc32 != expected) {
        return 0u;
    }

    /* Grundplausibilitaet gegen korrupte Werte (Feinvalidierung in audio_engine_init) */
    if (stored->cfg.sample_rate_hz < 44100u || stored->cfg.sample_rate_hz > 192000u) {
        return 0u;
    }
    if (!isfinite(stored->pot_cal.min_raw) || !isfinite(stored->pot_cal.max_raw) ||
        !isfinite(stored->pot_cal.gamma) ||
        (stored->pot_cal.max_raw - stored->pot_cal.min_raw) < 256.0f) {
        return 0u;
    }

    *cfg     = stored->cfg;
    if (stored->version < 4u) {
        cfg->dac_profile = 0;
        cfg->dac_bck = 0;
    }
    if (stored->version < 5u) {
        /* V5 renumbered dspmax_dem_mode_t / dspmax_dem_spread_t -> reset safely */
        cfg->dem_mode = DSPMAX_DEM_OFF;
        cfg->dem_spread = DSPMAX_DEM_SPREAD_OFF;
    }
    *pot_cal = stored->pot_cal;
    if (stored->version == 1u || cfg->menu_hold_100ms < DSPMAX_MENU_HOLD_MIN_100MS ||
        cfg->menu_hold_100ms > DSPMAX_MENU_HOLD_MAX_100MS) {
        cfg->menu_hold_100ms = DSPMAX_MENU_HOLD_DEFAULT_100MS;
    }
    // V3 uses the last byte of ARM's V1/V2 tail padding.
    if (stored->version < 3u || cfg->latency_profile > 4u) cfg->latency_profile = 0;
    return stored->version;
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
