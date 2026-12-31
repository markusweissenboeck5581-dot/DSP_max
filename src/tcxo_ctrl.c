/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - Dual-TCXO Taktsteuerung (Break-Before-Make OE + RP2350 FC0 + GPOUT0)
 * ============================================================================ */

#include "tcxo_ctrl.h"
#include "pico/stdlib.h"
#include "pico/time.h"
#include "hardware/gpio.h"
#include "hardware/clocks.h"
#include "hardware/structs/clocks.h"

static tcxo_status_t g_tcxo = {
    .active_family      = DSPMAX_CLK_FAMILY_44K,
    .ext_tcxo_detected  = false,
    .gpout0_mclk_active = false,
    .measured_gpin0_khz = 0u
};

dspmax_clk_family_t tcxo_family_for_fs(uint32_t fs_hz) {
    if (fs_hz == 44100u || fs_hz == 88200u || fs_hz == 176400u) {
        return DSPMAX_CLK_FAMILY_44K;
    }
    return DSPMAX_CLK_FAMILY_48K;
}

uint32_t tcxo_nominal_hz_for_family(dspmax_clk_family_t family) {
    return (family == DSPMAX_CLK_FAMILY_44K) ? DSPMAX_TCXO_44K_HZ : DSPMAX_TCXO_48K_HZ;
}

/* Misst GPIN0 (GPIO 20) ueber den RP2350-Hardware-Frequenzzaehler FC0 mit Timeout-Schutz */
void tcxo_gpin_start(void) {
    fc_hw_t *fc = &clocks_hw->fc0;
    fc->src = CLOCKS_FC0_SRC_VALUE_NULL;
    fc->ref_khz = clock_get_hz(clk_ref) / 1000u;
    fc->interval = 10u;
    fc->min_khz = 0u;
    fc->max_khz = 0x01ffffffu;
    fc->src = CLOCKS_FC0_SRC_VALUE_CLKSRC_GPIN0;
}

uint32_t tcxo_gpin_finish(void) {
    fc_hw_t *fc = &clocks_hw->fc0;
    const bool done = fc->src == CLOCKS_FC0_SRC_VALUE_CLKSRC_GPIN0 &&
                      (fc->status & CLOCKS_FC0_STATUS_DONE_BITS);
    uint32_t khz = done ? fc->result >> CLOCKS_FC0_RESULT_KHZ_LSB : 0u;
    fc->src = CLOCKS_FC0_SRC_VALUE_NULL;
    return khz;
}

static uint32_t measure_gpin0_khz_safe(void) {
    fc_hw_t *fc = &clocks_hw->fc0;
    absolute_time_t deadline = make_timeout_time_ms(5);

    while ((fc->status & CLOCKS_FC0_STATUS_RUNNING_BITS) != 0u) {
        if (time_reached(deadline)) {
            return 0u;
        }
        tight_loop_contents();
    }

    tcxo_gpin_start();

    deadline = make_timeout_time_ms(5);
    while ((fc->status & CLOCKS_FC0_STATUS_DONE_BITS) == 0u) {
        if (time_reached(deadline)) {
            fc->src = CLOCKS_FC0_SRC_VALUE_NULL;
            return 0u;
        }
        tight_loop_contents();
    }

    return tcxo_gpin_finish();
}

void tcxo_ctrl_init(void) {
    /* Beide OE-Ausgaenge zwingend zuerst auf LOW (beide TCXOs im Tri-State / Hi-Z) */
    gpio_init(DSPMAX_TCXO_44K_OE_PIN);
    gpio_init(DSPMAX_TCXO_48K_OE_PIN);
    gpio_put(DSPMAX_TCXO_44K_OE_PIN, false);
    gpio_put(DSPMAX_TCXO_48K_OE_PIN, false);
    gpio_set_dir(DSPMAX_TCXO_44K_OE_PIN, GPIO_OUT);
    gpio_set_dir(DSPMAX_TCXO_48K_OE_PIN, GPIO_OUT);
    gpio_set_slew_rate(DSPMAX_TCXO_44K_OE_PIN, GPIO_SLEW_RATE_SLOW);
    gpio_set_slew_rate(DSPMAX_TCXO_48K_OE_PIN, GPIO_SLEW_RATE_SLOW);
    gpio_set_drive_strength(DSPMAX_TCXO_44K_OE_PIN, GPIO_DRIVE_STRENGTH_2MA);
    gpio_set_drive_strength(DSPMAX_TCXO_48K_OE_PIN, GPIO_DRIVE_STRENGTH_2MA);

    /* GPIO 20 als GPIN0-Takteingang konfigurieren (Pull-Down haelt unbestueckten Pin ruhig) */
    gpio_set_function(DSPMAX_EXT_MCLK_GPIN0_PIN, GPIO_FUNC_GPCK);
    gpio_pull_down(DSPMAX_EXT_MCLK_GPIN0_PIN);
}

bool tcxo_ctrl_select_family(dspmax_clk_family_t family) {
    /* 1. Break-Before-Make: beide TCXOs abschalten -> Tri-State-Totzeit abwarten */
    gpio_put(DSPMAX_TCXO_44K_OE_PIN, false);
    gpio_put(DSPMAX_TCXO_48K_OE_PIN, false);
    sleep_ms(DSPMAX_TCXO_DEADTIME_MS);

    /* 2. Genau einen Ziel-TCXO freigeben & Einschwingzeit abwarten */
    if (family == DSPMAX_CLK_FAMILY_44K) {
        gpio_put(DSPMAX_TCXO_44K_OE_PIN, true);
    } else {
        gpio_put(DSPMAX_TCXO_48K_OE_PIN, true);
    }
    sleep_ms(DSPMAX_TCXO_SETTLE_MS);

    /* 3. Externe 512x-Frequenz an GPIN0 (GPIO 20) per Hardware-FC0 verifizieren */
    const uint32_t expected_khz = tcxo_nominal_hz_for_family(family) / 1000u;
    const uint32_t measured_khz = measure_gpin0_khz_safe();
    const uint32_t tol_khz      = expected_khz / 50u; /* +-2 % Toleranzfenster */
    const bool     valid        = (measured_khz >= (expected_khz - tol_khz)) &&
                                  (measured_khz <= (expected_khz + tol_khz));

    g_tcxo.active_family      = family;
    g_tcxo.measured_gpin0_khz = measured_khz;
    g_tcxo.ext_tcxo_detected  = valid;
    return valid;
}

bool tcxo_ctrl_enable_hw_mclk(bool enable) {
    if (enable && g_tcxo.ext_tcxo_detected) {
        /* RP2350 Hardware-GPOUT0 auf GPIO 13: direkter Ganzzahl-Teiler /2 aus GPIN0
         * (22,5792 MHz / 2 = 11,2896 MHz bzw. 24,5760 MHz / 2 = 12,2880 MHz -> 0 Jitter!) */
        clock_gpio_init_int_frac16(DSPMAX_MCLK_OUT_PIN,
                                   CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_VALUE_CLKSRC_GPIN0,
                                   2u, 0u);
        g_tcxo.gpout0_mclk_active = true;
        return true;
    }

    if (g_tcxo.gpout0_mclk_active) {
        clock_stop(clk_gpout0);
        g_tcxo.gpout0_mclk_active = false;
    }
    return false;
}

void tcxo_ctrl_disable_all(void) {
    gpio_put(DSPMAX_TCXO_44K_OE_PIN, false);
    gpio_put(DSPMAX_TCXO_48K_OE_PIN, false);
    if (g_tcxo.gpout0_mclk_active) {
        clock_stop(clk_gpout0);
        g_tcxo.gpout0_mclk_active = false;
    }
    g_tcxo.ext_tcxo_detected  = false;
    g_tcxo.measured_gpin0_khz = 0u;
}

void tcxo_ctrl_get_status(tcxo_status_t *out_status) {
    *out_status = g_tcxo;
}
