/* ============================================================================
 * DSPMax (PMD100-Edition) - Hauptprogramm (DSP_max.c)
 *
 * Essentielle Hardware- & Modul-Initialisierungen:
 *   1. QMI-Flash-Taktteiler sicher im RAM auf /4 (76,8 MHz @ 307,2 MHz)
 *   2. RP2350 System-PLL auf exakt 307,2 MHz (1536 MHz VCO / 5)
 *   3. UART0 auf GPIO 16/17 (konfliktfrei zu I2S_IN_DATA auf GPIO 1)
 *   4. I2C0 (GPIO 8/9, 400 kHz) -> SSD1309 128x64 OLED Display (0x3C)
 *   5. Drehencoder + Pushbutton (GPIO 18/19/21; GPIO 20 frei fuer ext. 3,3V MCLK)
 *   6. Audio-Engine (PIO0 RX/MCLK, PIO1 DAC-TX, DMA_IRQ_0 + Core 1 im SRAM)
 *   7. Vereinheitlichte Menue-Statemachine (OLED + Drehencoder + USART)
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
 * Essentielle Hardware-Initialisierung (QMI-Flash, 307,2 MHz PLL, UART, I2C)
 * ============================================================================ */
static void system_hardware_init(void) {
    /* 1. Kernspannung auf 1,20 V & QSPI-Flash-Teiler auf /4 absichern (76,8 MHz) */
    vreg_set_voltage(VREG_VOLTAGE_1_20);
    sleep_ms(10);
    set_flash_clkdiv_safe(4u);

    /* 2. RP2350 Systemtakt auf exakt 307,2 MHz (1536 MHz VCO / 5) */
    set_sys_clock_pll(1536u * MHZ, 5u, 1u);

    /* 3. USART-Konsole auf GPIO 16 (TX) / GPIO 17 (RX) starten */
    stdio_init_all();

    /* 4. I2C0-Bus fuer SSD1309 128x64 OLED Display (400 kHz) */
    i2c_init(DSPMAX_I2C_PORT, DSPMAX_I2C_BAUD_HZ);
    gpio_set_function(DSPMAX_I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(DSPMAX_I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(DSPMAX_I2C_SDA_PIN);
    gpio_pull_up(DSPMAX_I2C_SCL_PIN);
}

/* ============================================================================
 * Hauptfunktion: Alle essentiellen Inits & UI-Hauptschleife
 * ============================================================================ */
int main(void) {
    /* 1. Basis-Hardware (QMI /4, 307,2 MHz PLL, UART0, I2C0) + Mute-Relais sofort LOW */
    system_hardware_init();
    gpio_init(DSPMAX_MUTE_RELAY_PIN);
    gpio_set_dir(DSPMAX_MUTE_RELAY_PIN, GPIO_OUT);
    gpio_put(DSPMAX_MUTE_RELAY_PIN, false);

    /* 2. Event-Log & Watchdog-Diagnose initialisieren */
    event_log_init();
    if (watchdog_caused_reboot()) {
        event_log_push(EVT_WARN, EVT_WDT_REBOOT, 1u);
    }

    /* 3. Encoder-Button & 10k-Poti init; bei gehaltenem Encoder-Button -> Factory-Reset */
    rotary_encoder_init(&g_encoder, DSPMAX_ENC_A_PIN, DSPMAX_ENC_B_PIN, DSPMAX_ENC_BTN_PIN);
    volume_pot_init(&g_vol_pot, DSPMAX_VOL_POT_PIN, DSPMAX_VOL_POT_ADC_CH);

    dspmax_runtime_config_t start_cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
    volume_pot_cal_t        pot_cal;
    volume_pot_get_cal(&g_vol_pot, &pot_cal);

    if (!gpio_get(DSPMAX_ENC_BTN_PIN)) {
        (void)config_store_factory_reset();
        event_log_push(EVT_WARN, EVT_CFG_RESET, 1u);
    } else if (config_store_load(&start_cfg, &pot_cal)) {
        volume_pot_set_cal(&g_vol_pot, &pot_cal);
        event_log_push(EVT_INFO, EVT_CFG_LOADED, 1u);
    } else {
        event_log_push(EVT_INFO, EVT_CFG_DEFAULT, 0u);
    }
    start_cfg.volume_step = volume_pot_get_step(&g_vol_pot);

    /* 4. Echtzeit-Audio-Engine starten (laeuft in DMA_IRQ_0 + Core 1 im SRAM) */
    audio_engine_init(&start_cfg);

    /* 5. Bedienelemente (SSD1309 OLED, USART-Parser) & Power-On-Self-Test (POST) */
    const bool oled_ok = ssd1309_init(&g_oled, DSPMAX_I2C_PORT, DSPMAX_OLED_I2C_ADDR);
    uart_parser_init(&g_uart_parser);

    audio_engine_status_t post_st;
    audio_engine_get_status(&post_st);
    if (post_st.ext_tcxo_detected) {
        const uint16_t mhz_x100 = (tcxo_family_for_fs(start_cfg.sample_rate_hz) == DSPMAX_CLK_FAMILY_44K)
                                      ? 2258u : 2458u;
        event_log_push(EVT_INFO, EVT_POST_TCXO_OK, mhz_x100);
    } else {
        event_log_push(EVT_WARN, EVT_POST_TCXO_FALLBACK, 0u);
    }
    if (!oled_ok) {
        event_log_push(EVT_WARN, EVT_POST_OLED_MISSING, DSPMAX_OLED_I2C_ADDR);
    }
    event_log_push(EVT_INFO, EVT_BOOT_OK, 0u);

    /* Mute-Relais freigeben, sobald Audio-Engine stabil laeuft */
    gpio_put(DSPMAX_MUTE_RELAY_PIN, !post_st.muted);

    /* 6. Vereinheitlichte Menue-Statemachine & Hardware-Watchdog (4 s) starten */
    ui_menu_init(&g_oled, &g_encoder, &g_vol_pot, &g_uart_parser);
    watchdog_enable(4000u, true);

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
    audio_engine_status_t st;
    audio_engine_get_status(&st);
    printf("Dual-TCXO: OE44k=GPIO%u OE48k=GPIO%u GPIN0=GPIO%u (%s, MCLK via %s)\n",
           (unsigned)DSPMAX_TCXO_44K_OE_PIN,
           (unsigned)DSPMAX_TCXO_48K_OE_PIN,
           (unsigned)DSPMAX_EXT_MCLK_GPIN0_PIN,
           st.ext_tcxo_detected ? "EXT TCXO OK" : "Int-PLL Fallback",
           st.hw_mclk_active ? "HW-GPOUT0/2" : "PIO0-SM1");
    printf("Latenz: %.2f ms (<4 ms) | Start-Volume: %u%% (%.1f dB)\n",
           (double)st.latency_ms,
           (unsigned)audio_engine_get_volume_step(),
           (double)audio_engine_get_volume_db());
    printf("Steuerung: Drehencoder + Pushbutton oder USART ('menu' / 'help')\n");

    /* 6. Hauptschleife: Nicht-blockierendes UI- & USART-Polling
     *    (Audio-Signalverarbeitung laeuft deterministisch im DMA_IRQ_0 + Core 1) */
    while (true) {
        watchdog_update();
        ui_menu_poll();
        tight_loop_contents();
    }
}
