/* ============================================================================
 * DSPMax - Persistente Flash-Konfiguration (letzter 4-KB-Sektor, CRC32)
 * ============================================================================ */

#include "config_store.h"
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/flash.h"
#include "hardware/flash.h"

#define CONFIG_STORE_MAGIC    0x44535031u /* "DSP1" */
#define CONFIG_STORE_VERSION  1u
#define CONFIG_FLASH_OFFSET   (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)

typedef struct {
    uint32_t                magic;
    uint32_t                version;
    dspmax_runtime_config_t cfg;
    volume_pot_cal_t        pot_cal;
    uint32_t                crc32;
} config_blob_t;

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

typedef struct {
    uint8_t page[FLASH_PAGE_SIZE];
    bool    erase_only;
} flash_op_ctx_t;

static void flash_op_callback(void *param) {
    const flash_op_ctx_t *ctx = (const flash_op_ctx_t *)param;
    flash_range_erase(CONFIG_FLASH_OFFSET, FLASH_SECTOR_SIZE);
    if (!ctx->erase_only) {
        flash_range_program(CONFIG_FLASH_OFFSET, ctx->page, FLASH_PAGE_SIZE);
    }
}

bool config_store_load(dspmax_runtime_config_t *cfg, volume_pot_cal_t *pot_cal) {
    if (!cfg || !pot_cal) {
        return false;
    }
    const config_blob_t *stored = (const config_blob_t *)(XIP_BASE + CONFIG_FLASH_OFFSET);
    if (stored->magic != CONFIG_STORE_MAGIC || stored->version != CONFIG_STORE_VERSION) {
        return false;
    }
    const uint32_t expected = calc_crc32(stored, sizeof(config_blob_t) - sizeof(uint32_t));
    if (stored->crc32 != expected) {
        return false;
    }

    /* Grundplausibilitaet gegen korrupte Werte */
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
    flash_op_ctx_t ctx;
    memset(&ctx, 0xFF, sizeof(ctx));
    ctx.erase_only = false;

    config_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic   = CONFIG_STORE_MAGIC;
    blob.version = CONFIG_STORE_VERSION;
    blob.cfg     = *cfg;
    blob.pot_cal = *pot_cal;
    blob.crc32   = calc_crc32(&blob, sizeof(config_blob_t) - sizeof(uint32_t));

    if (sizeof(blob) > FLASH_PAGE_SIZE) {
        return false;
    }
    memcpy(ctx.page, &blob, sizeof(blob));
    return (flash_safe_execute(flash_op_callback, &ctx, 500u) == PICO_OK);
}

bool config_store_factory_reset(void) {
    flash_op_ctx_t ctx;
    memset(&ctx, 0xFF, sizeof(ctx));
    ctx.erase_only = true;
    return (flash_safe_execute(flash_op_callback, &ctx, 500u) == PICO_OK);
}
