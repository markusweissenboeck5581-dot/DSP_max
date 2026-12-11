/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax (PMD100-Edition) - Hauptprogramm (DSP_max.c)
 *
 * Boot-Sequenz (Trouble-Free-Setup):
 *   1. QMI-Flash-Teiler /4 im RAM, VREG 1,20 V, System-PLL 307,2 MHz,
 *      UART0 (GPIO 16/17), I2C0 (GPIO 8/9, 400 kHz)
 *   2. Mute-Relais (GPIO 12) sofort LOW, Watchdog-Ursache sichern,
 *      Boot-Watchdog (8 s) aktivieren
 *   3. OLED (SSD1309, 0x3C), Encoder (GPIO 18/19/21), 10k-Poti (GPIO 28 / ADC2)
 *   4. Optionaler Factory-Reset (Encoder-Taster 3 s beim Einschalten halten)
 *   5. Flash-Konfiguration laden (CRC32) oder Defaults
 *   6. Audio-Engine (PIO0/1/2, DMA_IRQ_0 + Core 1 im SRAM); GPIO 20 = EXT MCLK (GPIN0)
 *   7. Power-On-Self-Test (TCXO-Messung, OLED, Poti) -> Event-Log
 *   8. Menue-Statemachine, Laufzeit-Watchdog (4 s)
 *   9. Hauptschleife: UI/USART + Supervisor (verzoegerte Relais-Freigabe, Auto-Mute)
 * ============================================================================ */

#include <stdio.h>
#include "pico.h"
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/clocks.h"
#include "hardware/vreg.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "hardware/structs/qmi.h"

#include "src/dspmax_config.h"
#include "src/audio_engine.h"
#include "src/ssd1309.h"
#include "src/rotary_encoder.h"
#include "src/volume_pot.h"
#include "src/uart_parser.h"
#include "src/ui_menu.h"
#include "src/event_log.h"
#include "src/config_store.h"

#define DSPMAX_WDT_BOOT_MS        8000u   /* grosszuegig fuer FIR-Design & TCXO-Probe */
#define DSPMAX_WDT_RUN_MS         4000u
#define DSPMAX_FACTORY_HOLD_MS    3000u

static ssd1309_t        g_oled;
static rotary_encoder_t g_encoder;
static volume_pot_t     g_vol_pot;
static uart_parser_t    g_uart_parser;

/* ============================================================================
 * Sicherer QMI-Flash-Teiler-Wechsel im RAM vor dem Hochtakten auf 307,2 MHz
 * ============================================================================ */
static void __no_inline_not_in_flash_func(set_flash_clkdiv_safe)(uint32_t clkdiv) {
    uint32_t save = save_and_disable_interrupts();
    hw_write_masked(&qmi_hw->m[0].timing,
                    clkdiv << QMI_M0_TIMING_CLKDIV_LSB,
                    QMI_M0_TIMING_CLKDIV_BITS);
    restore_interrupts(save);
}

/* ============================================================================
 * Basis-Hardware (QMI-Flash, 307,2 MHz PLL, UART, I2C)
 * ============================================================================ */
static void system_hardware_init(void) {
    /* VREG 1,20 V fuer 307,2 MHz (bei Instabilitaet einzelner Exemplare: 1,25 V) */
    vreg_set_voltage(VREG_VOLTAGE_1_20);
    sleep_ms(10);
    set_flash_clkdiv_safe(4u);

    set_sys_clock_pll(1536u * MHZ, 5u, 1u);   /* 1536 MHz VCO / 5 = 307,2 MHz */
    stdio_init_all();

    i2c_init(DSPMAX_I2C_PORT, DSPMAX_I2C_BAUD_HZ);
    gpio_set_function(DSPMAX_I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(DSPMAX_I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(DSPMAX_I2C_SDA_PIN);
    gpio_pull_up(DSPMAX_I2C_SCL_PIN);
}

static void mute_relay_init_off(void) {
    gpio_init(DSPMAX_MUTE_RELAY_PIN);
    gpio_put(DSPMAX_MUTE_RELAY_PIN, false);
    gpio_set_dir(DSPMAX_MUTE_RELAY_PIN, GPIO_OUT);
}

static void oled_message(bool oled_ok, const char *l1, const char *l2) {
    if (!oled_ok) {
        return;
    }
    ssd1309_clear(&g_oled);
    ssd1309_draw_str(&g_oled, 2u, 16u, l1, false);
    ssd1309_draw_str(&g_oled, 2u, 32u, l2, false);
    ssd1309_flush(&g_oled);
}

/* Factory-Reset nur bei bewusst 3 s gehaltenem Encoder-Taster (entprellt, abbrechbar) */
static bool factory_reset_requested(bool oled_ok) {
    sleep_ms(20); /* Pull-up einschwingen lassen */
    if (gpio_get(DSPMAX_ENC_BTN_PIN)) {
        return false;
    }
    printf("Factory-Reset: Taster %u s gedrueckt halten ...\n", (unsigned)(DSPMAX_FACTORY_HOLD_MS / 1000u));
    oled_message(oled_ok, "FACTORY RESET?", "Taster 3s halten");

    for (uint32_t t = 0u; t < DSPMAX_FACTORY_HOLD_MS; t += 10u) {
        watchdog_update();
        sleep_ms(10);
        if (gpio_get(DSPMAX_ENC_BTN_PIN)) {
            printf("Factory-Reset abgebrochen.\n");
            oled_message(oled_ok, "FACTORY RESET", "abgebrochen");
            sleep_ms(500);
            return false;
        }
    }
    oled_message(oled_ok, "FACTORY RESET", "ausgefuehrt");
    return true;
}

/* Power-On-Self-Test: Ergebnisse landen im Event-Log (OLED '!' + UART 'log') */
static void run_post(bool oled_ok, const dspmax_runtime_config_t *cfg, const audio_engine_status_t *st) {
    if (cfg->clk_source == DSPMAX_CLK_SRC_INTERNAL) {
        event_log_push(EVT_INFO, EVT_POST_TCXO_FALLBACK, 0u);
    } else if (st->ext_tcxo_detected) {
        event_log_push(EVT_INFO, EVT_POST_TCXO_OK, (uint16_t)(st->measured_tcxo_khz / 10u));
    } else {
        event_log_push(EVT_WARN, EVT_POST_TCXO_FALLBACK, (uint16_t)(st->measured_tcxo_khz / 10u));
    }
    if (!oled_ok) {
        event_log_push(EVT_WARN, EVT_POST_OLED_MISSING, DSPMAX_OLED_I2C_ADDR);
    }
    uint16_t spread = 0u;
    if (!volume_pot_self_test(&g_vol_pot, &spread)) {
        event_log_push(EVT_WARN, EVT_POST_POT_RANGE, spread);
    }
}

/* ============================================================================
 * Hauptfunktion
 * ============================================================================ */
int main(void) {
    /* 1. Basis-Hardware */
    system_hardware_init();

    /* 2. Relais sofort stumm; Watchdog-Ursache VOR watchdog_enable() sichern */
    mute_relay_init_off();
    const bool wdt_reboot = watchdog_enable_caused_reboot();
    watchdog_enable(DSPMAX_WDT_BOOT_MS, true);

    event_log_init();
    if (wdt_reboot) {
        event_log_push(EVT_WARN, EVT_WDT_REBOOT, 1u);
    }

    /* 3. Bedienelemente */
    const bool oled_ok = ssd1309_init(&g_oled, DSPMAX_I2C_PORT, DSPMAX_OLED_I2C_ADDR);
    rotary_encoder_init(&g_encoder, DSPMAX_ENC_A_PIN, DSPMAX_ENC_B_PIN, DSPMAX_ENC_BTN_PIN);
    volume_pot_init(&g_vol_pot, DSPMAX_VOL_POT_PIN, DSPMAX_VOL_POT_ADC_CH);
    uart_parser_init(&g_uart_parser);
    watchdog_update();

    /* 4./5. Factory-Reset oder Flash-Konfiguration laden (Core 1 laeuft noch nicht) */
    dspmax_runtime_config_t start_cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
    volume_pot_cal_t        pot_cal;
    volume_pot_get_cal(&g_vol_pot, &pot_cal);

    if (factory_reset_requested(oled_ok)) {
        (void)config_store_factory_reset();
        event_log_push(EVT_WARN, EVT_CFG_RESET, 1u);
    } else if (config_store_load(&start_cfg, &pot_cal)) {
        volume_pot_set_cal(&g_vol_pot, &pot_cal);
        event_log_push(EVT_INFO, EVT_CFG_LOADED, 1u);
    } else {
        event_log_push(EVT_INFO, EVT_CFG_DEFAULT, 0u);
    }
    start_cfg.volume_step = volume_pot_get_step(&g_vol_pot);
    watchdog_update();

    /* 6. Echtzeit-Audio-Engine (Relais bleibt aus; Freigabe nur ueber Supervisor) */
    audio_engine_init(&start_cfg);
    watchdog_update();

    /* 7. Power-On-Self-Test */
    audio_engine_status_t st;
    audio_engine_get_status(&st);
    run_post(oled_ok, &start_cfg, &st);
    event_log_push(EVT_INFO, EVT_BOOT_OK, 0u);

    /* 8. Menue & Laufzeit-Watchdog */
    ui_menu_init(&g_oled, &g_encoder, &g_vol_pot, &g_uart_parser);
    watchdog_enable(DSPMAX_WDT_RUN_MS, true);

    printf("\n=== DSPMax (PMD100-Edition) RP2350 ===\n");
    printf("sys_clk: %lu Hz | UART0: GPIO%u/%u | OLED SSD1309: %s\n",
           (unsigned long)clock_get_hz(clk_sys),
           (unsigned)DSPMAX_UART_TX_PIN,
           (unsigned)DSPMAX_UART_RX_PIN,
           oled_ok ? "OK (0x3C)" : "nicht erkannt");
    printf("Menue-Enc: A=GPIO%u B=GPIO%u BTN=GPIO%u | Vol-Poti (10k lin): GPIO%u (ADC%u)\n",
           (unsigned)DSPMAX_ENC_A_PIN,
           (unsigned)DSPMAX_ENC_B_PIN,
           (unsigned)DSPMAX_ENC_BTN_PIN,
           (unsigned)DSPMAX_VOL_POT_PIN,
           (unsigned)DSPMAX_VOL_POT_ADC_CH);
    printf("Dual-TCXO: OE44k=GPIO%u OE48k=GPIO%u GPIN0=GPIO%u (%s, %lu kHz, MCLK via %s)\n",
           (unsigned)DSPMAX_TCXO_44K_OE_PIN,
           (unsigned)DSPMAX_TCXO_48K_OE_PIN,
           (unsigned)DSPMAX_EXT_MCLK_GPIN0_PIN,
           st.ext_tcxo_detected ? "EXT TCXO OK" : "Int-PLL Fallback",
           (unsigned long)st.measured_tcxo_khz,
           st.hw_mclk_active ? "HW-GPOUT0/2" : "PIO0-SM1");
    printf("Latenz: %.2f ms (<4 ms) | Start-Volume: %u%% (%.1f dB) | Mute-Relais: GPIO%u\n",
           (double)st.latency_ms,
           (unsigned)audio_engine_get_volume_step(),
           (double)audio_engine_get_volume_db(),
           (unsigned)DSPMAX_MUTE_RELAY_PIN);
    printf("Steuerung: Drehencoder + Pushbutton oder USART ('menu' / 'help' / 'log')\n");

    /* 9. Hauptschleife (Audio laeuft deterministisch im DMA_IRQ_0 + Core 1) */
    while (true) {
        watchdog_update();
        ui_menu_poll();
        audio_engine_poll_supervisor();
        tight_loop_contents();
    }
}
