/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_SOFT_VCXO_H
#define DSPMAX_SOFT_VCXO_H

#include <stdint.h>
#include <stdbool.h>
#include "hardware/pio.h"

typedef struct {
    float kp;
    float ki;
    float integral;
    float trim_ppm;
    float    base_mclk_div;
    float    base_dac_div;
    float    base_dem_div;
    float    dem_dac_ratio;     /* >0: track quantized last_dac_fixed for 0.000 Hz drift */
    float    dem_spread_scale;
    uint32_t last_mclk_fixed;   /* Cached 16.8 divider to avoid redundant PIO writes */
    uint32_t last_dac_fixed;
    uint32_t last_dem_fixed;
    PIO   mclk_pio;
    uint  mclk_sm;
    bool  mclk_pio_enabled;
    PIO   dac_pio;
    uint  dac_sm;
    uint  dac_sm_inv;
    bool  dac_dual_sm;
    PIO   dem_pio;
    uint  dem_sm;
    bool  dem_enabled;
    bool  sync_lock;
} soft_vcxo_t;

void  soft_vcxo_init(soft_vcxo_t *vcxo,
                     PIO mclk_pio, uint mclk_sm, bool mclk_pio_enabled,
                     PIO dac_pio,  uint dac_sm,
                     float base_mclk_div, float base_dac_div);

/* Schaltet zwischen asynchronem VCXO-Trim und festem Ganzzahl-Sync-Betrieb um */
void  soft_vcxo_set_sync_lock(soft_vcxo_t *vcxo, bool locked);

/* Setzt die PI-Regelbandbreite (0=Slow/Low-Jitter, 1=Normal, 2=Fast/Track) */
void  soft_vcxo_set_bandwidth(soft_vcxo_t *vcxo, uint8_t bw_mode);

/* Aktiviert synchrones Mit-Trimmen der 2. DAC-SM (PIO1 SM1 bei TDA1541_SIM_BAL) */
void  soft_vcxo_set_dac_dual_sm(soft_vcxo_t *vcxo, uint dac_sm_inv, bool enabled);

/* Synchronisiert optional den Dual-DEM-Takt (PIO2 SM0) mit dem quantisierten DAC-Teiler */
void  soft_vcxo_set_dem(soft_vcxo_t *vcxo, PIO dem_pio, uint dem_sm,
                        float base_dem_div, float dem_dac_ratio, bool enabled);

/* Wendet einen momentanen Spread-DEM-Skalierungsfaktor auf PIO2 SM0 an (im RAM) */
void  soft_vcxo_apply_dem_spread(soft_vcxo_t *vcxo, float spread_scale);

/* Setzt Integrator & Trim zurueck und stellt die Nominal-PIO-Teiler wieder her */
void  soft_vcxo_reset(soft_vcxo_t *vcxo);

/* RAM-residente PI-Regelstufe (sicher aus DMA-IRQ aufrufbar) */
float soft_vcxo_update(soft_vcxo_t *vcxo, int32_t fifo_error_frames);

#endif /* DSPMAX_SOFT_VCXO_H */
