#ifndef DSPMAX_CONFIG_STORE_H
#define DSPMAX_CONFIG_STORE_H

#include <stdbool.h>
#include "dspmax_config.h"
#include "volume_pot.h"

/* ============================================================================
 * DSPMax - Persistente Flash-Konfiguration (letzter 4-KB-Sektor, CRC32)
 *
 * Speichert Runtime-Konfiguration + ADC2-Poti-Kalibrierung sicher im Flash
 * ueber pico_flash (flash_safe_execute, multicore-/IRQ-sicher).
 * ============================================================================ */

bool config_store_load(dspmax_runtime_config_t *cfg, volume_pot_cal_t *pot_cal);
bool config_store_save(const dspmax_runtime_config_t *cfg, const volume_pot_cal_t *pot_cal);
bool config_store_factory_reset(void);

#endif /* DSPMAX_CONFIG_STORE_H */
