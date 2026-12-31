/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax (PMD100-Edition) - Hauptprogramm (DSP_max.c)
 *
 * Boot-Sequenz (Trouble-Free-Setup):
 *   1. VREG 1,50 V, QMI-Flash-Teiler /7 im RAM (73,1 MHz), System-PLL 512 MHz
 *      (1536 MHz VCO / 3, aus 12-MHz-XOSC), UART0 (GPIO 0/1), I2C0 (400 kHz)
 *      + automatisches Watchdog-Rueckfallprofil (307,2 MHz @ 1,20 V, QMI /4)
 *   2. Mute-Relais (GPIO 2) sofort LOW, Watchdog-Ursache sichern,
 *      Boot-Watchdog (8 s) aktivieren
 *   3. OLED (I2C or 3SPI), Encoder (GPIO 26/27/3), 10k-Poti (GPIO 28 / ADC2)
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
#include "hardware/clocks.h"
#include "hardware/vreg.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "hardware/structs/qmi.h"
#include "hardware/structs/watchdog.h"

#include "src/dspmax_config.h"
#include "src/audio_engine.h"
#include "src/york_sync.h"
#ifdef DSPMAX_SSD1322
#include "src/pio_resources.h"
#else
#include "hardware/i2c.h"
#endif
#include "src/oled.h"
#include "src/rotary_encoder.h"
#include "src/volume_pot.h"
#include "src/uart_parser.h"
#include "src/ui_menu.h"
#include "src/event_log.h"
#include "src/config_store.h"

#define DSPMAX_WDT_BOOT_MS        8000u   /* grosszuegig fuer FIR-Design & TCXO-Probe */
#define DSPMAX_WDT_RUN_MS         4000u
#define DSPMAX_FACTORY_HOLD_MS    3000u
#define DSPMAX_BOOT_MAGIC_PRIMARY 0x44535038u /* "DSP8" - Primaer-Takt-Boot laeuft */
#define DSPMAX_BOOT_MAGIC_FB      0x44535046u /* "DSPF" - 307,2-MHz-Rueckfall aktiv */

static oled_t        g_oled;
static rotary_encoder_t g_encoder;
static volume_pot_t     g_vol_pot;
static uart_parser_t    g_uart_parser;
static uint32_t pll_changed_ms;

// Called only with audio quiescent. All three primary profiles use 1.50 V
// and QSPI /7. clk_peri stays on the USB PLL (48 MHz) in this SDK build.
void board_switch_audio_pll(uint32_t hz) {
    if (hz == clock_get_hz(clk_sys)) return;
    if (DSPMAX_CLOCK_MHZ != 512 || clock_get_hz(clk_sys) == DSPMAX_FB_SYS_CLOCK_HZ ||
        (hz != 508000000u && hz != 480000000u && hz != 512000000u))
        panic("Invalid ext MCLK PLL transition");
    watchdog_update();
    watchdog_hw->scratch[0] = DSPMAX_BOOT_MAGIC_PRIMARY;
    const uint32_t state = save_and_disable_interrupts();
    set_sys_clock_pll(hz * 3u, 3u, 1u);
    restore_interrupts(state);
    if (clock_get_hz(clk_sys) != hz) panic("ext MCLK PLL frequency");
#ifdef DSPMAX_SSD1322
    if (g_oled.present)
        pio_sm_set_clkdiv(DSPMAX_AUX_PIO, SM_OLED, (float)hz / 10000000.0f);
#else
    i2c_set_baudrate(DSPMAX_I2C_PORT, DSPMAX_I2C_BAUD_HZ);
#endif
    pll_changed_ms = to_ms_since_boot(get_absolute_time());
}

/* ============================================================================
 * Sicherer QMI-Flash-Teiler-Wechsel im RAM vor dem Hochtakten auf 512 MHz
 * ============================================================================ */
static void __no_inline_not_in_flash_func(set_flash_clkdiv_safe)(uint32_t clkdiv) {
    uint32_t save = save_and_disable_interrupts();
    hw_write_masked(&qmi_hw->m[0].timing,
                    clkdiv << QMI_M0_TIMING_CLKDIV_LSB,
                    QMI_M0_TIMING_CLKDIV_BITS);
    /* QMI_M0_TIMING.CLKDIV requires a completed external access before
     * speeding up clk_sys. Bypass XIP cache so the read reaches QMI. */
    __dsb();
    (void)*(const volatile uint32_t *)XIP_NOCACHE_NOALLOC_BASE;
    __dsb();
    __isb();
    restore_interrupts(save);
}

/* ============================================================================
 * Basis-Hardware (VREG, QMI-Flash, 512-MHz-PLL bzw. 307,2-MHz-Rueckfall, UART, I2C)
 * ============================================================================ */
static void system_hardware_init(bool use_fallback) {
    if (use_fallback) {
        vreg_set_voltage(DSPMAX_FB_VREG);
        sleep_ms(10);
        set_flash_clkdiv_safe(DSPMAX_FB_FLASH_CLKDIV);
        set_sys_clock_pll(DSPMAX_FB_PLL_VCO_HZ, DSPMAX_FB_PLL_POSTDIV1, DSPMAX_FB_PLL_POSTDIV2);
    } else {
#if DSPMAX_CLOCK_MHZ == 512
        /* Required for 1.50 V operation; never lift the limit on the fallback path. */
        vreg_disable_voltage_limit();
#endif
        vreg_set_voltage(DSPMAX_VREG);
        sleep_ms(10);
        set_flash_clkdiv_safe(DSPMAX_FLASH_CLKDIV);
        set_sys_clock_pll(DSPMAX_PLL_VCO_HZ, DSPMAX_PLL_POSTDIV1, DSPMAX_PLL_POSTDIV2);
    }
    stdio_init_all();

#ifndef DSPMAX_SSD1322
    i2c_init(DSPMAX_I2C_PORT, DSPMAX_I2C_BAUD_HZ);
    gpio_set_function(DSPMAX_I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(DSPMAX_I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(DSPMAX_I2C_SDA_PIN);
    gpio_pull_up(DSPMAX_I2C_SCL_PIN);
    gpio_set_slew_rate(DSPMAX_I2C_SDA_PIN, GPIO_SLEW_RATE_FAST);
    gpio_set_slew_rate(DSPMAX_I2C_SCL_PIN, GPIO_SLEW_RATE_FAST);
    gpio_set_drive_strength(DSPMAX_I2C_SDA_PIN, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_drive_strength(DSPMAX_I2C_SCL_PIN, GPIO_DRIVE_STRENGTH_12MA);
#endif
}

static void mute_relay_init_off(void) {
    gpio_init(DSPMAX_MUTE_RELAY_PIN);
    gpio_put(DSPMAX_MUTE_RELAY_PIN, false);
    gpio_set_dir(DSPMAX_MUTE_RELAY_PIN, GPIO_OUT);
}

static void status_led_init(void) {
#ifdef PICO_DEFAULT_LED_PIN
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_put(PICO_DEFAULT_LED_PIN, false);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    gpio_set_slew_rate(PICO_DEFAULT_LED_PIN, GPIO_SLEW_RATE_SLOW);
    gpio_set_drive_strength(PICO_DEFAULT_LED_PIN, GPIO_DRIVE_STRENGTH_2MA);
#endif
}

/* On-board LED blink rate reflects DSP CPU load:
 *   0..10% : once every 2 s (2000 ms period, 100 ms pulse)
 *  11..49% : once every 1 s (1000 ms period, 100 ms pulse)
 *  >= 50%  : 3x per second  ( 333 ms period, 100 ms pulse) */
static void status_led_poll(uint8_t cpu_load_pct) {
#ifdef PICO_DEFAULT_LED_PIN
    static uint32_t s_cycle_start_ms = 0u;
    static bool     s_led_on         = false;

    const uint32_t period_ms  = (cpu_load_pct <= 10u) ? 2000u :
                                (cpu_load_pct <  50u) ? 1000u : 333u;
    const uint32_t now_ms     = to_ms_since_boot(get_absolute_time());
    uint32_t       elapsed_ms = now_ms - s_cycle_start_ms;
    if (elapsed_ms >= period_ms) {
        s_cycle_start_ms = now_ms;
        elapsed_ms       = 0u;
    }

    const bool want_on = (elapsed_ms < 100u);
    if (want_on != s_led_on) {
        gpio_put(PICO_DEFAULT_LED_PIN, want_on);
        s_led_on = want_on;
    }
#else
    (void)cpu_load_pct;
#endif
}

static void oled_message(bool oled_ok, const char *l1, const char *l2) {
    if (!oled_ok) {
        return;
    }
    oled_clear(&g_oled);
    oled_draw_str(&g_oled, (OLED_WIDTH - 128u) / 2u + 2u, 16u, l1, false);
    oled_draw_str(&g_oled, (OLED_WIDTH - 128u) / 2u + 2u, 32u, l2, false);
    oled_flush(&g_oled);
}

/* Factory reset only when encoder button is held for 3s on boot (debounced, cancellable) */
static bool factory_reset_requested(bool oled_ok) {
    sleep_ms(20); /* Allow pull-up to settle */
    if (gpio_get(DSPMAX_ENC_BTN_PIN)) {
        return false;
    }
    printf("Factory Reset: hold button for %u s ...\n", (unsigned)(DSPMAX_FACTORY_HOLD_MS / 1000u));
    oled_message(oled_ok, "FACTORY RESET?", "Hold button 3s");

    for (uint32_t t = 0u; t < DSPMAX_FACTORY_HOLD_MS; t += 10u) {
        watchdog_update();
        sleep_ms(10);
        if (gpio_get(DSPMAX_ENC_BTN_PIN)) {
            printf("Factory Reset cancelled.\n");
            oled_message(oled_ok, "FACTORY RESET", "cancelled");
            sleep_ms(500);
            return false;
        }
    }
    oled_message(oled_ok, "FACTORY RESET", "done");
    return true;
}

/* Power-On Self-Test: results go to Event Log (OLED '!' + UART 'log') */
static void run_post(bool oled_ok, const dspmax_runtime_config_t *cfg, const audio_engine_status_t *st) {
    if (word_sync_source(cfg->clk_source)) {
        // GP20 is checked passively once RX DMA and the foreground are running.
    } else if (cfg->clk_source == DSPMAX_CLK_SRC_INTERNAL) {
        event_log_push(EVT_INFO, EVT_POST_TCXO_FALLBACK, 0u);
    } else if (st->ext_tcxo_detected) {
        event_log_push(EVT_INFO, EVT_POST_TCXO_OK, (uint16_t)(st->measured_tcxo_khz / 10u));
    } else {
        event_log_push(EVT_WARN, EVT_POST_TCXO_FALLBACK, (uint16_t)(st->measured_tcxo_khz / 10u));
    }
#ifndef DSPMAX_SSD1322
    if (!oled_ok) {
        event_log_push(EVT_WARN, EVT_POST_OLED_MISSING, DSPMAX_OLED_I2C_ADDR);
    }
#else
    (void)oled_ok;
#endif
    if (cfg->vol_pot_enabled) {
        uint16_t spread = 0u;
        if (!volume_pot_self_test(&g_vol_pot, &spread)) {
            event_log_push(EVT_WARN, EVT_POST_POT_RANGE, spread);
        }
    }
}

/* ============================================================================
 * Hauptfunktion
 * ============================================================================ */
#if DSPMAX_CLOCK_MHZ == 512 && DSPMAX_ENABLE_PERF_DIAG
#include "src/perf_diag.h"

/* Arm once via SWD after boot. The bench never stores settings or drives
 * the mute relay high. Only the foreground takes snapshots. */
volatile uint32_t lab_request;
volatile uint32_t lab_result[20];
perf_diag_state_t lab_perf;

#include "src/lab_matrix.h"
static void lab_poll(void) {
    static uint32_t start;
    static unsigned phase;
    static bool stress;
    static siggen_config_t gen;
    static dspmax_runtime_config_t saved;
    static audio_engine_status_t before;
    if (lab_request && !phase && !matrix_phase) {
        audio_engine_get_config(&saved);
        if (word_sync_source(saved.clk_source)) {
            lab_request = 0;
            lab_result[0] = 4;
            return;
        }
    }
    if (matrix_phase || (!phase && lab_request==0x44535039u)) {
        matrix_poll();
        return;
    }
    uint32_t now = time_us_32();
    if (!phase) {
        const uint32_t request = lab_request;
        if (request != 0x44535035u && request != 0x44535036u && request != 0x44535037u) return;
        stress = request == 0x44535036u;
        lab_request = 0;
        audio_engine_get_config(&saved);
        audio_engine_get_status(&before);
        audio_engine_get_siggen_config(&gen);
        // Separate explicit SWD request to resume a sweep after a firmware restart.
        if (request == 0x44535037u) {
            if (!before.muted && !before.rx_locked && !before.relay_on &&
                gen.wave == SIGGEN_WAVE_OFF && gen.level_dbfs <= -3.0f &&
                (saved.input_source == DSPMAX_INPUT_SIGGEN || saved.input_source == DSPMAX_INPUT_I2S_SLAVE))
                audio_engine_set_siggen_wave(SIGGEN_WAVE_SWEEP);
            return;
        }
        if (stress) {
            if (clock_get_hz(clk_sys) != 512000000u || saved.sample_rate_hz != 44100u ||
                saved.osr_factor != DSPMAX_OSR_16X || saved.filter_mode == DSPMAX_FILTER_NOS ||
                audio_engine_max_osr_for(saved.dac_mode, 48000u) != DSPMAX_OSR_16X ||
                saved.input_source != DSPMAX_INPUT_SIGGEN || gen.wave == SIGGEN_WAVE_OFF ||
                before.muted || !before.relay_on) {
                lab_result[0] = 4;
                return;
            }
            gpio_set_outover(DSPMAX_MUTE_RELAY_PIN, GPIO_OVERRIDE_LOW);
            audio_engine_set_mute(true);
            audio_engine_set_sample_rate(48000u);
            audio_engine_set_shaper_order(DSPMAX_SHAPER_5TH);
            audio_engine_set_mute(false);
            start = time_us_32();
            lab_result[0] = phase = 1;
            return;
        }
        if (clock_get_hz(clk_sys) != 512000000u || saved.sample_rate_hz != 44100u ||
            saved.osr_factor != 8 || saved.input_source != DSPMAX_INPUT_I2S_SLAVE ||
            before.relay_on || before.rx_locked || before.muted) {
            lab_result[0] = 4;
            return;
        }
        gpio_set_outover(DSPMAX_MUTE_RELAY_PIN, GPIO_OVERRIDE_LOW);
        volume_pot_set_enabled(&g_vol_pot, false);
        audio_engine_set_vol_pot_enabled(false);
        audio_engine_set_volume_step(65);
        audio_engine_set_siggen_level_db(-36.0f);
        audio_engine_set_siggen_freq(1000.0f);
        audio_engine_set_siggen_channel(SIGGEN_CH_BOTH);
        audio_engine_set_siggen_wave(SIGGEN_WAVE_SINE);
        start = now;
        lab_result[0] = phase = 1;
    } else if (phase == 1 && now - start >= 1000000u) {
        lab_result[1] = frequency_count_khz(CLOCKS_FC0_SRC_VALUE_CLK_SYS);
        lab_result[2] = vreg_get_voltage();
        lab_result[3] = qmi_hw->m[0].timing;
        audio_engine_get_status(&before);
        perf_diag_reset();
        start = time_us_32();
        lab_result[0] = phase = 2;
    } else if (phase == 2 && now - start >= (stress ? 60000000u : 10000000u)) {
        audio_engine_status_t after;
        dspmax_runtime_config_t cfg;
        perf_diag_get_snapshot(&lab_perf);
        audio_engine_get_status(&after);
        audio_engine_get_config(&cfg);
        lab_result[4] = now - start;
        lab_result[5] = after.core1_timeouts - before.core1_timeouts;
        lab_result[6] = after.late_refills - before.late_refills;
        lab_result[7] = after.dma_rx_underruns - before.dma_rx_underruns;
        lab_result[8] = after.dma_rx_overruns - before.dma_rx_overruns;
        lab_result[9] = after.cpu_load_pct;
        lab_result[10] = cfg.input_source;
        lab_result[11] = cfg.volume_step;
        lab_result[12] = gpio_get(DSPMAX_MUTE_RELAY_PIN);
        lab_result[13] = cfg.dither_enabled;
        lab_result[14] = cfg.shaper_order;
        lab_result[15] = cfg.clk_mode;
        lab_result[16] = cfg.sample_rate_hz;
        lab_result[17] = cfg.osr_factor;
        lab_result[18] = cfg.dac_mode;
        lab_result[19] = cfg.output_bits;
        if (stress) {
            audio_engine_set_mute(true);
            audio_engine_set_sample_rate(saved.sample_rate_hz);
            audio_engine_set_shaper_order(saved.shaper_order);
            gpio_set_outover(DSPMAX_MUTE_RELAY_PIN, GPIO_OVERRIDE_NORMAL);
            audio_engine_set_mute(false);
            phase = 0;
            lab_result[0] = 3;
            return;
        }
        audio_engine_set_siggen_wave(SIGGEN_WAVE_OFF);
        audio_engine_set_volume_step(saved.volume_step);
        audio_engine_set_vol_pot_enabled(saved.vol_pot_enabled);
        volume_pot_set_enabled(&g_vol_pot, saved.vol_pot_enabled);
        audio_engine_poll_supervisor();
        gpio_set_outover(DSPMAX_MUTE_RELAY_PIN, GPIO_OVERRIDE_NORMAL);
        phase = 0;
        lab_result[0] = 3;
    }
}
#endif

int main(void) {
    /* 1. Watchdog-Ursache VOR watchdog_enable() pruefen -> ggf. 307,2-MHz-Rueckfall */
    const bool wdt_reboot   = watchdog_enable_caused_reboot();
    const bool use_fallback = wdt_reboot &&
                              (watchdog_hw->scratch[0] == DSPMAX_BOOT_MAGIC_PRIMARY ||
                               watchdog_hw->scratch[0] == DSPMAX_BOOT_MAGIC_FB);
    watchdog_hw->scratch[0] = use_fallback ? DSPMAX_BOOT_MAGIC_FB : DSPMAX_BOOT_MAGIC_PRIMARY;

    /* Arm before switching PLL so a failed clock switch falls back to 307.2 MHz. */
    watchdog_enable(DSPMAX_WDT_BOOT_MS, true);
    system_hardware_init(use_fallback);

    /* 2. Relais sofort stumm; Boot-Watchdog aktivieren */
    mute_relay_init_off();
    status_led_init();
    watchdog_enable(DSPMAX_WDT_BOOT_MS, true);

    event_log_init();
    if (wdt_reboot) {
        event_log_push(EVT_WARN, EVT_WDT_REBOOT, 1u);
    }

    /* 3. Bedienelemente */
    const bool oled_ok = oled_init(&g_oled);
    rotary_encoder_init(&g_encoder, DSPMAX_ENC_A_PIN, DSPMAX_ENC_B_PIN, DSPMAX_ENC_BTN_PIN);
    volume_pot_init(&g_vol_pot, DSPMAX_VOL_POT_PIN, DSPMAX_VOL_POT_ADC_CH);
    uart_parser_init(&g_uart_parser);
    watchdog_update();

    /* 4./5. Factory-Reset oder Flash-Konfiguration laden (Core 1 laeuft noch nicht) */
    dspmax_runtime_config_t start_cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
    volume_pot_cal_t        pot_cal;
    volume_pot_get_cal(&g_vol_pot, &pot_cal);

    uint32_t loaded_version;
    if (factory_reset_requested(oled_ok)) {
        (void)config_store_factory_reset();
        event_log_push(EVT_WARN, EVT_CFG_RESET, 1u);
    } else if ((loaded_version = config_store_load(&start_cfg, &pot_cal)) != 0u) {
        volume_pot_set_cal(&g_vol_pot, &pot_cal);
        event_log_push(EVT_INFO, EVT_CFG_LOADED, loaded_version);
    } else {
        event_log_push(EVT_INFO, EVT_CFG_DEFAULT, 0u);
    }
    volume_pot_set_enabled(&g_vol_pot, start_cfg.vol_pot_enabled);
    volume_pot_set_filter_mode(&g_vol_pot, (uint8_t)start_cfg.vol_pot_filter);
    if (start_cfg.vol_pot_enabled) {
        start_cfg.volume_step = volume_pot_get_step(&g_vol_pot);
    }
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
    printf("sys_clk: %lu Hz (%s) | UART0: GPIO%u/%u | OLED: %s\n",
           (unsigned long)clock_get_hz(clk_sys),
           use_fallback ? "FALLBACK 1.20V Flash/4" :
               (DSPMAX_CLOCK_MHZ == 512 ? "1.50V Flash/7" :
                DSPMAX_CLOCK_MHZ == 381 ? "381MHz 1.25V Flash/5" : "LAB 1.25V Flash/6"),
           (unsigned)DSPMAX_UART_TX_PIN,
           (unsigned)DSPMAX_UART_RX_PIN,
           oled_ok ? OLED_READY : "not detected");
    printf("Menu Enc: A=GPIO%u B=GPIO%u BTN=GPIO%u | Vol Pot (10k lin): GPIO%u (ADC%u, %s)\n",
           (unsigned)DSPMAX_ENC_A_PIN,
           (unsigned)DSPMAX_ENC_B_PIN,
           (unsigned)DSPMAX_ENC_BTN_PIN,
           (unsigned)DSPMAX_VOL_POT_PIN,
           (unsigned)DSPMAX_VOL_POT_ADC_CH,
           start_cfg.vol_pot_enabled ? "ON" : "OFF");
    if (start_cfg.clk_source == DSPMAX_CLK_SRC_BCLK)
        printf("BCLK Sync: waiting for GP11 and 64x I2S, both OE low, GP13 off\n");
    else if (start_cfg.clk_source == DSPMAX_CLK_SRC_EXT_MCLK)
        printf("ext MCLK: GP20 waiting, %s, GP13 off\n", DSPMAX_LOCAL_TCXO ? "local TCXO" : "both OE low");
    else printf("Dual-TCXO: OE44k=GPIO%u OE48k=GPIO%u GPIN0=GPIO%u (%s, %lu kHz, MCLK via %s)\n",
           (unsigned)DSPMAX_TCXO_44K_OE_PIN,
           (unsigned)DSPMAX_TCXO_48K_OE_PIN,
           (unsigned)DSPMAX_EXT_MCLK_GPIN0_PIN,
           st.ext_tcxo_detected ? "EXT TCXO OK" : "Int-PLL Fallback",
           (unsigned long)st.measured_tcxo_khz,
           st.hw_mclk_active ? "HW-GPOUT0/2" : "PIO0-SM1");
    printf("Latency: %.2f ms (<4 ms) | Start Volume: %u%% (%.1f dB) | Mute Relay: GPIO%u\n",
           (double)st.latency_ms,
           (unsigned)audio_engine_get_volume_step(),
           (double)audio_engine_get_volume_db(),
           (unsigned)DSPMAX_MUTE_RELAY_PIN);
    printf("Control: Rotary encoder + pushbutton or USART ('menu' / 'help' / 'log')\n");

    /* 9. Hauptschleife (Audio laeuft deterministisch im DMA_IRQ_0 + Core 1) */
    while (true) {
        watchdog_update();
        if ((DSPMAX_CLOCK_MHZ == 512 || DSPMAX_CLOCK_MHZ == 381) &&
            watchdog_hw->scratch[0] != 0u &&
            (uint32_t)(to_ms_since_boot(get_absolute_time()) - pll_changed_ms) >= 5000u) {
            watchdog_hw->scratch[0] = 0u;
        }
        ui_menu_poll();
#if DSPMAX_CLOCK_MHZ == 512 && DSPMAX_ENABLE_PERF_DIAG
        lab_poll();
#endif
        audio_engine_poll_supervisor();
        status_led_poll(audio_engine_get_cpu_load_pct());
        tight_loop_contents();
    }
}
