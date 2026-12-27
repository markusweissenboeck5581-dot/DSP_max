/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - Vereinheitlichte Bedienmenue-Statemachine (OLED + Encoder + USART)
 *
 * Bedienung ueber Drehencoder + Pushbutton:
 *   - Home/Status: Drehen -> Status-Seite 1..3 | Kurzdruck -> Hauptmenue
 *                  Langdruck (>= 700 ms) -> Soft-Mute umschalten
 *   - Im Menue:    Drehen -> Cursor + Auto-Scroll | Kurzdruck -> Auswaehlen
 *                  Langdruck -> Eine Ebene zurueck
 * Bedienung ueber USART:
 *   - Alle Direktbefehle ('filter ...', 'dac ...', 'gen ...', 'status', ...)
 *     und Ziffern-Navigation ('menu', '1'..'9', '0') jederzeit synchron aktiv.
 * ============================================================================ */

#include "ui_menu.h"
#include "filter_profiles.h"
#include <stdio.h>
#include <string.h>
#include "pico/time.h"
#include "hardware/clocks.h"
#include "hardware/structs/qmi.h"
#include "hardware/regs/addressmap.h"
#include "dspmax_config.h"
#include "audio_engine.h"
#include "event_log.h"
#include "config_store.h"
#include "perf_diag.h"

extern char __bss_end__[];

#define OLED_VISIBLE_ROWS   5u
#define OLED_ROW_START_Y    13u
#define OLED_ROW_PITCH_Y    10u

static oled_t        *g_oled           = NULL;
static rotary_encoder_t *g_enc            = NULL;
static volume_pot_t     *g_vol_pot        = NULL;
static uart_parser_t    *g_uart           = NULL;
static bool              g_ui_initialized = false;

static menu_state_t      g_state        = MENU_STATE_IDLE;
static uint8_t           g_cursor       = 0u;
static uint8_t           g_scroll       = 0u;
static uint8_t           g_home_page    = 0u;
static uint8_t           g_pinout_page  = 0u;
static bool              g_vol_edit_mode    = false;
static bool              g_vol_dim_active   = false;
static uint8_t           g_vol_dim_prev_step = DSPMAX_VOL_DEFAULT_STEP;
static uint8_t           g_siggen_edit_mode  = 0u; /* 0 = nav, 1 = freq, 2 = level */
static siggen_wave_t     g_siggen_last_wave  = SIGGEN_WAVE_SINE;
static bool              g_oled_dirty   = true;
static bool              g_diag_enabled = false;
static absolute_time_t   g_next_oled_refresh;
static absolute_time_t   g_next_uart_diag;

/* ============================================================================
 * Klartext-Namen (Kurz fuer 128px OLED, Lang fuer USART)
 * ============================================================================ */
static const char *input_name(dspmax_input_source_t s) {
    if (s == DSPMAX_INPUT_SPDIF)  return "S/PDIF";
    if (s == DSPMAX_INPUT_SIGGEN) return "Signal Gen (int)";
    return "I2S-Slave";
}

static const char *filter_short(dspmax_filter_mode_t f) {
    const filter_profile_t *profile = filter_profile(f);
    return profile ? profile->label : "Unknown";
}

static const char *dac_short(dspmax_dac_mode_t d) {
    switch (d) {
        case DSPMAX_DAC_BURRBROWN_20:    return "BurrBrown 20b";
        case DSPMAX_DAC_BURRBROWN_18:    return "BurrBrown 18b";
        case DSPMAX_DAC_BURRBROWN_16:    return "BurrBrown 16b";
        case DSPMAX_DAC_TDA1387_BAL:     return "TDA1387 BAL";
        case DSPMAX_DAC_TDA1541_SIM:     return "TDA1541 SIM";
        case DSPMAX_DAC_TDA1541_SIM_BAL: return "TDA1541 BAL";
        case DSPMAX_DAC_TDA1540:         return "TDA1540 14b";
        case DSPMAX_DAC_TDA1541_STAG:    return "TDA1541 Stag";
        default:                         return "BurrBrown 24b";
    }
}

static const char *shaper_short(uint8_t order) {
    if (order == DSPMAX_SHAPER_2ND) return "2nd";
    if (order == DSPMAX_SHAPER_1ST) return "1st";
    return "OFF";
}

static const char *siggen_wave_short(siggen_wave_t w) {
    switch (w) {
        case SIGGEN_WAVE_SINE:    return "Sine";
        case SIGGEN_WAVE_SWEEP:   return "Log-Sweep";
        case SIGGEN_WAVE_WHITE:   return "White Noise";
        case SIGGEN_WAVE_IMPULSE: return "Dirac 50ms";
        case SIGGEN_WAVE_SQUARE:  return "Square";
        case SIGGEN_WAVE_IMD:     return "CCIF 19+20k";
        case SIGGEN_WAVE_JTEST:   return "J-Test";
        default:                  return "OFF";
    }
}

static const char *siggen_ch_short(siggen_channel_t ch) {
    switch (ch) {
        case SIGGEN_CH_LEFT:   return "L";
        case SIGGEN_CH_RIGHT:  return "R";
        case SIGGEN_CH_INVERT: return "L/-R";
        default:               return "L+R";
    }
}

static const char *dem_short(dspmax_dem_mode_t m) {
    switch (m) {
        case DSPMAX_DEM_DIV8: return "1/8 Fs";
        case DSPMAX_DEM_DIV4: return "1/4 Fs";
        case DSPMAX_DEM_DIV2: return "1/2 Fs";
        case DSPMAX_DEM_1X:   return "1x Fs";
        case DSPMAX_DEM_2X:   return "2x Fs";
        case DSPMAX_DEM_3X:   return "3x Fs";
        default:              return "OFF";
    }
}

static const char *dem_spread_short(dspmax_dem_spread_t s) {
    if (s == DSPMAX_DEM_SPREAD_SIN) return "SIN";
    if (s == DSPMAX_DEM_SPREAD_COS) return "COS";
    return "OFF";
}

static const char *clk_src_short(dspmax_clk_source_t s) {
    if (s == DSPMAX_CLK_SRC_INTERNAL) return "INT PLL";
    if (s == DSPMAX_CLK_SRC_EXT_TCXO) return "EXT TCXO";
    return "AUTO";
}

static const char *vcxo_bw_short(dspmax_vcxo_bw_t b) {
    if (b == DSPMAX_VCXO_BW_SLOW) return "Slow";
    if (b == DSPMAX_VCXO_BW_FAST) return "Fast";
    return "Normal";
}

static const char *vol_curve_short(dspmax_vol_curve_t c) {
    if (c == DSPMAX_VOL_CURVE_LOG) return "Log";
    if (c == DSPMAX_VOL_CURVE_LIN) return "Lin";
    return "Perc";
}

static const char *pot_flt_short(dspmax_pot_flt_t f) {
    if (f == DSPMAX_POT_FLT_OFF) return "Off";
    if (f == DSPMAX_POT_FLT_MED) return "Med";
    return "Steep";
}

/* ============================================================================
 * Menu Structure Definition (item count & labels per menu state)
 * ============================================================================ */
static const char *menu_title(menu_state_t s) {
    switch (s) {
        case MENU_STATE_MAIN:          return "DSPMax Menu";
        case MENU_STATE_INPUT:         return "Input";
        case MENU_STATE_VOLUME:        return "Volume";
        case MENU_STATE_FILTER:        return "Digital Filter";
        case MENU_STATE_DAC:           return "DAC Output";
        case MENU_STATE_AUDIO_OPTS:    return "Audio Opts";
        case MENU_STATE_SAMPLERATE:    return "Sample Rate";
        case MENU_STATE_OSR:           return "Oversampling";
        case MENU_STATE_SIGGEN:        return "Signal Generator";
        case MENU_STATE_SIGGEN_PARAMS: return "SigGen Presets";
        case MENU_STATE_DEM:           return "DEM Clock";
        case MENU_STATE_SLEW:          return "PIO Slew-Rate";
        case MENU_STATE_CLOCKING:      return "Clocking";
        case MENU_STATE_PINOUT:        return "Pico2 Pinout";
        case MENU_STATE_EVENTS:        return "Event Log";
        default:                       return "DSPMax";
    }
}

static uint8_t menu_item_count(menu_state_t s) {
    switch (s) {
        case MENU_STATE_MAIN:          return 16u; /* 15 items + Close */
        case MENU_STATE_INPUT:         return 4u;  /* 3 sources + Back */
        case MENU_STATE_VOLUME:        return 8u;  /* 7 options + Back */
        case MENU_STATE_FILTER:        return FILTER_PROFILE_COUNT + 1u;
        case MENU_STATE_DAC:           return 10u; /* 9 DACs + Back */
        case MENU_STATE_AUDIO_OPTS:    return 13u; /* 5 bits + 2 dither + 3 shaper + clk + mute + Back */
        case MENU_STATE_SAMPLERATE:    return 8u;  /* 6 rates + Auto-Fs + Back */
        case MENU_STATE_OSR:           return 5u;  /* 8x, 4x, 2x, 1x NOS + Back */
        case MENU_STATE_SIGGEN:        return 7u;  /* State, Wave, Freq, Level, Ch, Presets + Back */
        case MENU_STATE_SIGGEN_PARAMS: return 14u; /* 13 Presets + Back */
        case MENU_STATE_DEM:           return 9u;  /* OFF, 1/8..3x, Spread-DEM + Back */
        case MENU_STATE_SLEW:          return 3u;  /* OFF, LIM + Back */
        case MENU_STATE_CLOCKING:      return 9u;  /* 7 options + status line + Back */
        default:                       return 0u;
    }
}

static const uint32_t k_sample_rates[6] = {
    44100u, 48000u, 88200u, 96000u, 176400u, 192000u
};
static const uint8_t k_osr_factors[4] = { 8u, 4u, 2u, 1u };

typedef struct {
    const char *label;
    uint8_t     kind; /* 0 = Freq, 1 = Level */
    float       fval;
} siggen_preset_t;

static const siggen_preset_t k_siggen_presets[13] = {
    { " Freq 20 Hz",      0u,    20.0f },
    { " Freq 100 Hz",     0u,   100.0f },
    { " Freq 440 Hz",     0u,   440.0f },
    { " Freq 997 Hz",     0u,   997.0f },
    { " Freq 1000 Hz",    0u,  1000.0f },
    { " Freq 10000 Hz",   0u, 10000.0f },
    { " Freq 19000 Hz",   0u, 19000.0f },
    { " Freq 20000 Hz",   0u, 20000.0f },
    { " Level 0 dBFS",    1u,     0.0f },
    { " Level -3 dBFS",   1u,    -3.0f },
    { " Level -20 dBFS",  1u,   -20.0f },
    { " Level -60 dBFS",  1u,   -60.0f },
    { " Level -90 dBFS",  1u,   -90.0f }
};

static const uint8_t k_word_bits[5] = { 24u, 20u, 18u, 16u, 14u };

/* Returns label + optional active '*' marker for item `idx` (0-based) */
static void menu_item_label(menu_state_t s, uint8_t idx, char *buf, size_t len) {
    dspmax_runtime_config_t cfg;
    audio_engine_status_t   st;
    siggen_config_t         sg;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    audio_engine_get_siggen_config(&sg);

    const uint8_t last = (uint8_t)(menu_item_count(s) - 1u);
    if (idx == last) {
        snprintf(buf, len, (s == MENU_STATE_MAIN) ? "< Close" : "< Back");
        return;
    }

    switch (s) {
        case MENU_STATE_MAIN: {
            static const char *const k_main[15] = {
                " Input", " Volume", " Signal Generator", " Sample Rate",
                " Oversampling", " Digital Filter", " Audio Opts", " DAC Mode",
                " Clocking", " DEM Clock", " PIO Slew", " Pinout P01-40",
                " Events / Log", " Save Config", " Status"
            };
            if (idx == 12u && event_log_has_alert()) {
                snprintf(buf, len, "!Events / Log");
            } else {
                snprintf(buf, len, "%s", k_main[idx]);
            }
            break;
        }
        case MENU_STATE_INPUT: {
            const bool act = ((idx == 0u && cfg.input_source == DSPMAX_INPUT_I2S_SLAVE) ||
                              (idx == 1u && cfg.input_source == DSPMAX_INPUT_SPDIF) ||
                              (idx == 2u && cfg.input_source == DSPMAX_INPUT_SIGGEN));
            static const char *const k_in[3] = { "I2S-Slave", "S/PDIF", "Signal Gen (int)" };
            snprintf(buf, len, "%c%s", act ? '*' : ' ', k_in[idx]);
            break;
        }
        case MENU_STATE_VOLUME: {
            switch (idx) {
                case 0u:
                    if (g_vol_edit_mode) {
                        snprintf(buf, len, ">Level: [%3u%%]", (unsigned)cfg.volume_step);
                    } else {
                        snprintf(buf, len, " Level: %3u%%", (unsigned)cfg.volume_step);
                    }
                    break;
                case 1u:
                    snprintf(buf, len, "%cMute: %s", st.muted ? '*' : ' ', st.muted ? "ON" : "OFF");
                    break;
                case 2u:
                    snprintf(buf, len, "%cDim (-20dB): %s",
                             g_vol_dim_active ? '*' : ' ', g_vol_dim_active ? "ON" : "OFF");
                    break;
                case 3u:
                    snprintf(buf, len, " Src: %s", cfg.vol_pot_enabled ? "Pot+Enc" : "Encoder");
                    break;
                case 4u:
                    snprintf(buf, len, " Curve: %s", vol_curve_short(cfg.vol_curve));
                    break;
                case 5u:
                    snprintf(buf, len, " Pot Flt: %s", pot_flt_short(cfg.vol_pot_filter));
                    break;
                default:
                    snprintf(buf, len, " Ramp: %u ms", (unsigned)cfg.vol_ramp_ms);
                    break;
            }
            break;
        }
        case MENU_STATE_FILTER: {
            const bool act = cfg.filter_mode == filter_profiles[idx].id;
            snprintf(buf, len, "%c%s", act ? '*' : ' ', filter_profiles[idx].label);
            break;
        }
        case MENU_STATE_DAC: {
            const bool act = ((uint8_t)cfg.dac_mode == idx);
            snprintf(buf, len, "%c%s", act ? '*' : ' ', dac_short((dspmax_dac_mode_t)idx));
            break;
        }
        case MENU_STATE_AUDIO_OPTS: {
            if (idx < 5u) {
                const uint8_t b = k_word_bits[idx];
                snprintf(buf, len, "%cBits: %u Bit", (cfg.output_bits == b) ? '*' : ' ', (unsigned)b);
                break;
            }
            switch (idx) {
                case 5u: snprintf(buf, len, "%cDither: ON",    cfg.dither_enabled       ? '*' : ' '); break;
                case 6u: snprintf(buf, len, "%cDither: OFF",   !cfg.dither_enabled      ? '*' : ' '); break;
                case 7u: snprintf(buf, len, "%cShaper: OFF",   (cfg.shaper_order == 0u) ? '*' : ' '); break;
                case 8u: snprintf(buf, len, "%cShaper: 1st",   (cfg.shaper_order == 1u) ? '*' : ' '); break;
                case 9u: snprintf(buf, len, "%cShaper: 2nd",   (cfg.shaper_order == 2u) ? '*' : ' '); break;
                case 10u: snprintf(buf, len, "%cClock: %s",
                                   (cfg.clk_mode == DSPMAX_CLK_SYNC_SLAVE) ? '*' : ' ',
                                   (cfg.clk_mode == DSPMAX_CLK_SYNC_SLAVE) ? "SYNC Int" : "ASYNC VCXO");
                          break;
                default: snprintf(buf, len, "%cSoft-Mute: %s", st.muted ? '*' : ' ', st.muted ? "ON" : "OFF"); break;
            }
            break;
        }
        case MENU_STATE_SAMPLERATE: {
            if (idx < 6u) {
                snprintf(buf, len, "%c%lu Hz", (cfg.sample_rate_hz == k_sample_rates[idx]) ? '*' : ' ',
                         (unsigned long)k_sample_rates[idx]);
            } else {
                snprintf(buf, len, "%cAuto-Fs: %s", cfg.auto_fs ? '*' : ' ', cfg.auto_fs ? "ON" : "OFF");
            }
            break;
        }
        case MENU_STATE_OSR: {
            static const char *const k_lbl[4] = {
                "8x Oversamp.", "4x Oversamp.", "2x Oversamp.", "1x NOS"
            };
            snprintf(buf, len, "%c%s", (cfg.osr_factor == k_osr_factors[idx]) ? '*' : ' ', k_lbl[idx]);
            break;
        }
        case MENU_STATE_SIGGEN: {
            const bool          sg_on      = (cfg.input_source == DSPMAX_INPUT_SIGGEN &&
                                              sg.wave != SIGGEN_WAVE_OFF);
            const siggen_wave_t shown_wave = sg_on ? sg.wave : g_siggen_last_wave;
            switch (idx) {
                case 0u:
                    snprintf(buf, len, "%cState: %s", sg_on ? '*' : ' ', sg_on ? "ON" : "OFF");
                    break;
                case 1u:
                    snprintf(buf, len, " Wave: %s", siggen_wave_short(shown_wave));
                    break;
                case 2u:
                    if (g_siggen_edit_mode == 1u) {
                        snprintf(buf, len, ">Freq: [%5.0f Hz]", (double)sg.freq_hz);
                    } else {
                        snprintf(buf, len, " Freq: %5.0f Hz", (double)sg.freq_hz);
                    }
                    break;
                case 3u:
                    if (g_siggen_edit_mode == 2u) {
                        snprintf(buf, len, ">Level: [%4.0f dB]", (double)sg.level_dbfs);
                    } else {
                        snprintf(buf, len, " Level: %4.0f dB", (double)sg.level_dbfs);
                    }
                    break;
                case 4u:
                    snprintf(buf, len, " Channel: %s", siggen_ch_short(sg.channel));
                    break;
                default:
                    snprintf(buf, len, " > Presets (F/dB)");
                    break;
            }
            break;
        }
        case MENU_STATE_SIGGEN_PARAMS: {
            snprintf(buf, len, "%s", k_siggen_presets[idx].label);
            break;
        }
        case MENU_STATE_DEM: {
            if (idx < 7u) {
                const bool act = ((uint8_t)cfg.dem_mode == idx);
                snprintf(buf, len, "%c%s", act ? '*' : ' ', dem_short((dspmax_dem_mode_t)idx));
            } else {
                snprintf(buf, len, "%cSpread-DEM: %s",
                         (cfg.dem_spread != DSPMAX_DEM_SPREAD_OFF) ? '*' : ' ',
                         dem_spread_short(cfg.dem_spread));
            }
            break;
        }
        case MENU_STATE_SLEW: {
            if (idx == 0u) {
                snprintf(buf, len, "%cOFF (FAST/12mA)", !cfg.slew_limit ? '*' : ' ');
            } else {
                snprintf(buf, len, "%cLIM (SLOW 2/4mA)", cfg.slew_limit ? '*' : ' ');
            }
            break;
        }
        case MENU_STATE_CLOCKING: {
            switch (idx) {
                case 0u:
                    snprintf(buf, len, " Source: %s", clk_src_short(cfg.clk_source));
                    break;
                case 1u:
                    snprintf(buf, len, " Mode: %s",
                             (cfg.clk_mode == DSPMAX_CLK_SYNC_SLAVE) ? "SYNC Int" : "ASYNC VCXO");
                    break;
                case 2u:
                    snprintf(buf, len, " VCXO BW: %s", vcxo_bw_short(cfg.vcxo_bw));
                    break;
                case 3u:
                    snprintf(buf, len, " FIFO: %u Fr", (unsigned)cfg.fifo_target_frames);
                    break;
                case 4u:
                    snprintf(buf, len, " MCLK GP13: %s", cfg.mclk_out_enabled ? "ON" : "OFF");
                    break;
                case 5u:
                    snprintf(buf, len, " Auto-Fs: %s", cfg.auto_fs ? "ON" : "OFF");
                    break;
                case 6u:
                    snprintf(buf, len, " > TCXO Re-Scan");
                    break;
                default:
                    if (cfg.clk_source == DSPMAX_CLK_SRC_INTERNAL) {
                        snprintf(buf, len, " [IntPLL %+.0fppm]", (double)st.vcxo_trim_ppm);
                    } else if (st.ext_tcxo_detected) {
                        snprintf(buf, len, " [TCXO %.2fMHz]", (double)st.measured_tcxo_khz / 1000.0);
                    } else {
                        snprintf(buf, len, " [NoTCXO->PLL]");
                    }
                    break;
            }
            break;
        }
        default:
            buf[0] = '\0';
            break;
    }
}

/* ============================================================================
 * USART Status- & Menue-Ausgaben
 * ============================================================================ */
static void print_uart_status(void) {
    dspmax_runtime_config_t cfg;
    audio_engine_status_t   st;
    siggen_config_t         sg;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    audio_engine_get_siggen_config(&sg);

    const uint32_t out_fs = cfg.sample_rate_hz * (uint32_t)cfg.osr_factor;
    printf("\n=== DSPMax Status ===\n");
    printf("  Input     : %s | Lock: %s\n",
           input_name(cfg.input_source),
           (cfg.input_source == DSPMAX_INPUT_SIGGEN) ? "INTERNAL (0 ppm)" :
           (st.rx_locked ? "LOCKED" : "WAIT (Pre-Fill)"));
    if (cfg.input_source == DSPMAX_INPUT_SIGGEN) {
        printf("  SigGen    : %s | %.1f Hz | %.1f dBFS | Ch: %s\n",
               siggen_wave_short(sg.wave),
               (double)sg.freq_hz,
               (double)sg.level_dbfs,
               siggen_ch_short(sg.channel));
    }
    printf("  Filter    : %s | OSR: %ux (%lu Hz)\n",
           cfg.osr_factor == DSPMAX_OSR_1X ? "NOS (1x)" : filter_short(cfg.filter_mode),
           (unsigned)cfg.osr_factor,
           (unsigned long)out_fs);
    printf("  DAC Mode  : %s (%u-bit)\n", dac_short(cfg.dac_mode), (unsigned)cfg.output_bits);
    if (cfg.dac_mode == DSPMAX_DAC_TDA1387_BAL) {
        printf("  TDA1387   : Dual-Mono Balanced I2S -> BCK = %lu Hz (Limit: 18.4 MHz)\n",
               (unsigned long)(out_fs * 32u));
    }
    printf("  Dither    : %s | Shaper: %s%s | Soft-Mute: %s\n",
           cfg.dither_enabled ? "ON" : "OFF",
           shaper_short(cfg.shaper_order),
           (cfg.osr_factor <= DSPMAX_OSR_1X && cfg.shaper_order > 0u) ? " [1x-NOS Bypass]" : "",
           st.muted ? "ON" : "OFF");
    if (cfg.volume_step == 0u || st.muted) {
        printf("  Volume    : %u%% (-inf dB, %s) | Src: %s | Curve: %s | PotFlt: %s | Ramp: %ums\n",
               (unsigned)cfg.volume_step, st.muted ? "MUTE" : "MIN",
               cfg.vol_pot_enabled ? "Pot+Enc" : "Encoder",
               vol_curve_short(cfg.vol_curve),
               pot_flt_short(cfg.vol_pot_filter),
               (unsigned)cfg.vol_ramp_ms);
    } else {
        const bool iso_active = audio_engine_is_iso_headroom_active();
        const char *mode_txt  = iso_active
                                    ? "64-bit, ISO -4dB Headroom"
                                    : ((cfg.volume_step == DSPMAX_VOL_STEPS_MAX)
                                           ? "64-bit Bit-Perfect"
                                           : "64-bit Volume");
        printf("  Volume    : %u%% (%.1f dB, %s) | Src: %s | Curve: %s | PotFlt: %s | Ramp: %ums\n",
               (unsigned)cfg.volume_step,
               (double)audio_engine_get_volume_db(),
               mode_txt,
               cfg.vol_pot_enabled ? "Pot+Enc" : "Encoder",
               vol_curve_short(cfg.vol_curve),
               pot_flt_short(cfg.vol_pot_filter),
               (unsigned)cfg.vol_ramp_ms);
    }
    printf("  PIO Slew  : %s\n",
           cfg.slew_limit ? "LIM (SLOW, 2mA Data / 4mA Clock)" : "OFF (FAST, 12mA Max)");
    printf("  DEM Clock : %s (%.2f kHz, GPIO%u/%u, SLOW/2mA) | Spread-DEM: %s\n",
           dem_short(cfg.dem_mode),
           (double)(audio_engine_get_dem_hz() / 1000.0f),
           (unsigned)DSPMAX_DEM_OUT1_PIN,
           (unsigned)DSPMAX_DEM_OUT2_PIN,
           dem_spread_short(cfg.dem_spread));
    const uint32_t mclk_hz = tcxo_nominal_hz_for_family(st.clk_family) / 2u;
    printf("  SampleRate: %lu Hz (Auto-Fs: %s, Detected: %lu Hz) | Mode: %s\n",
           (unsigned long)cfg.sample_rate_hz,
           cfg.auto_fs ? "ON" : "OFF",
           (unsigned long)st.detected_fs_hz,
           (cfg.clk_mode == DSPMAX_CLK_SYNC_SLAVE) ? "SYNC (Integer)" : "ASYNC (Soft-VCXO)");
    printf("  Dual-TCXO : %s (%s, MCLK=%lu Hz via %s, OE=GPIO%u/%u)\n",
           (st.clk_family == DSPMAX_CLK_FAMILY_44K) ? "22.5792 MHz (44.1k)" : "24.5760 MHz (48k)",
           st.ext_tcxo_detected ? "GPIN0 OK" : "Int-PLL Fallback",
           (unsigned long)mclk_hz,
           st.hw_mclk_active ? "HW-GPOUT0/2" : "PIO0-SM1",
           (unsigned)DSPMAX_TCXO_44K_OE_PIN,
           (unsigned)DSPMAX_TCXO_48K_OE_PIN);
    printf("  Core 1 timeouts: %lu | Late DMA refills (RT-01): %lu\n",
           (unsigned long)st.core1_timeouts, (unsigned long)st.late_refills);
    printf("  Lat / DMA : %.2f ms (<4 ms) | FIFO %lu/%u Fr | UR=%lu OR=%lu | VCXO: %.2f ppm | OLED: %s\n\n",
           (double)st.latency_ms,
           (unsigned long)st.dma_rx_level,
           (unsigned)st.dma_rx_capacity,
           (unsigned long)st.dma_rx_underruns,
           (unsigned long)st.dma_rx_overruns,
           (double)st.vcxo_trim_ppm,
           (g_oled && g_oled->present) ? OLED_READY : "not detected");
}

static void print_uart_menu(menu_state_t s) {
    if (s == MENU_STATE_IDLE) {
        printf("[Menu closed - use 'menu', 'help' or rotary encoder]\n");
        return;
    }
    const uint8_t count = menu_item_count(s);
    printf("\n=== %s ===\n", menu_title(s));
    for (uint8_t i = 0u; i < count; ++i) {
        char lbl[28];
        menu_item_label(s, i, lbl, sizeof(lbl));
        if (i == (uint8_t)(count - 1u)) {
            printf("  [0] %s\n> ", lbl);
        } else {
            printf("  [%u] %s\n", (unsigned)(i + 1u), lbl);
        }
    }
}

/* ============================================================================
 * OLED-Rendering (128x64 / 256x64: 3-seitiger Live-Status & scrollbare Menues)
 * ============================================================================ */
/* Formatiert die aktuelle Lautstaerke kompakt rechtsbuendig (7 Zeichen) fuer die Kopfzeile */
static void format_vol_header(char *buf, size_t len) {
    dspmax_runtime_config_t cfg;
    audio_engine_status_t   st;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);

    if (st.muted || cfg.volume_step == 0u) {
        snprintf(buf, len, "   MUTE");
        return;
    }
    float db = audio_engine_get_volume_db();
    if (db > -0.05f) {
        snprintf(buf, len, "  0.0dB");
        return;
    }
    if (db < -99.9f) db = -99.9f;
    if (db > 0.0f)   db = 0.0f;
    unsigned db10 = (unsigned)(-db * 10.0f + 0.5f);
    if (db10 > 999u) db10 = 999u;
    if (db10 >= 100u) {
        snprintf(buf, len, "-%u.%udB", (db10 / 10u) & 0x7Fu, db10 % 10u);
    } else {
        snprintf(buf, len, " -%u.%udB", (db10 / 10u) & 0xFu, db10 % 10u);
    }
}

#ifdef DSPMAX_SSD1322
/* Two columns of 20 cells. Keep the 5x7 strokes at native panel resolution. */
static void wide_meter(unsigned x, unsigned y, unsigned segments, unsigned pct) {
    unsigned lit = (pct * segments + 50u) / 100u;
    for (unsigned i = 0; i < segments; ++i)
        for (unsigned dy = 0; dy < 5; ++dy)
            for (unsigned dx = 0; dx < 2; ++dx)
                oled_gray_pixel(g_oled, x + 3*i + dx, y + dy, i < lit ? 13 : 3);
}

static void wide_header(const char *title, const char *badge) {
    char volume[16];
    format_vol_header(volume, sizeof(volume));
    oled_text(g_oled, 3, 2, title, 15, 0);
    oled_text(g_oled, 135, 2, badge, 10, 0);
    if (event_log_has_alert()) oled_text(g_oled, 124, 2, "!", 15, 0);
    wide_meter(169, 3, 13, strstr(volume, "MUTE") ? 0 : audio_engine_get_volume_step());
    oled_text(g_oled, 212, 2, volume, 15, 0);
    for (unsigned x = 2; x < 254; ++x)
        oled_gray_pixel(g_oled, x, 11, x < 40 ? 12 : 4);
}

static void wide_field(unsigned column, unsigned row, const char *label, const char *value) {
    unsigned x = column ? 133 : 3;
    unsigned y = 15 + 10 * row;
    unsigned size = strlen(value);
    if (size > 20) size = 20;
    if (strlen(label) + size < 20)
        oled_text(g_oled, x, y, label, 8, 0);
    oled_text(g_oled, x + 6 * (20 - size), y, value, 15, 0);
}

static void wide_divider(unsigned x) {
    for (unsigned y = 15; y < 62; ++y) oled_gray_pixel(g_oled, x, y, 4);
}

static void wide_status(const dspmax_runtime_config_t *cfg, const audio_engine_status_t *st,
                        const siggen_config_t *sg) {
    char title[24], value[40];
    const bool gen = cfg->input_source == DSPMAX_INPUT_SIGGEN;
    const char *names[] = {"AUDIO", "CLOCK", "SYSTEM"};
    snprintf(title, sizeof(title), "DSPMax  %s  %u/3", names[g_home_page], g_home_page + 1u);
    wide_header(title, gen ? "GEN" : st->rx_locked ? "LOCK" : "WAIT");
    wide_divider(127);
    const unsigned rate = cfg->sample_rate_hz;
    const unsigned out = rate * cfg->osr_factor;
    if (g_home_page == 0) {
        wide_field(0, 0, gen ? "GEN" : "INPUT", gen ? siggen_wave_short(sg->wave) : input_name(cfg->input_source));
        snprintf(value, sizeof(value), "%u.%u kHz", rate / 1000, rate / 100 % 10);
        wide_field(0, 1, "RATE", value);
        snprintf(value, sizeof(value), "%ux  %u.%u kHz", cfg->osr_factor, out / 1000, out / 100 % 10);
        wide_field(0, 2, "OUT", value);
        wide_field(0, 3, "FIR", cfg->osr_factor == 1 ? "Bypass" : filter_short(cfg->filter_mode));
        wide_field(0, 4, "DAC", dac_short(cfg->dac_mode));
        wide_field(1, 0, "CLOCK", st->ext_tcxo_detected ? "TCXO" : "INT PLL");
        snprintf(value, sizeof(value), "%ub  NS %s", cfg->output_bits, shaper_short(cfg->shaper_order));
        wide_field(1, 1, "FORMAT", value);
        snprintf(value, sizeof(value), "%s / %s", cfg->dither_enabled ? "ON" : "OFF", cfg->slew_limit ? "LIM" : "OFF");
        wide_field(1, 2, "DITH/SLW", value);
        wide_field(1, 3, "CONTROL", cfg->vol_pot_enabled ? "Pot + Enc" : "Encoder");
        snprintf(value, sizeof(value), "%u%%", st->cpu_load_pct);
        wide_field(1, 4, "CPU", value);
        wide_meter(162, 56, 20, st->cpu_load_pct);
    } else if (g_home_page == 1) {
        wide_field(0, 0, "SOURCE", clk_src_short(cfg->clk_source));
        wide_field(0, 1, "TCXO", st->ext_tcxo_detected ? "Detected" : "Absent");
        wide_field(0, 2, "MCLK", !cfg->mclk_out_enabled ? "OFF" :
                   st->clk_family == DSPMAX_CLK_FAMILY_44K ? "11.2896 MHz" : "12.288 MHz");
        snprintf(value, sizeof(value), "%+.1f ppm", (double)st->vcxo_trim_ppm);
        wide_field(0, 3, cfg->clk_mode == DSPMAX_CLK_SYNC_SLAVE ? "SYNC" : "VCXO", value);
        snprintf(value, sizeof(value), "%s %s", dem_short(cfg->dem_mode),
                 cfg->dem_mode == DSPMAX_DEM_OFF ? "" : dem_spread_short(cfg->dem_spread));
        wide_field(0, 4, "DEM", value);
        snprintf(value, sizeof(value), "%lu / %u", (unsigned long)st->dma_rx_level, cfg->fifo_target_frames);
        wide_field(1, 0, "RX / SET", gen ? "--" : value);
        snprintf(value, sizeof(value), "%.2f ms", (double)st->latency_ms);
        wide_field(1, 1, "LATENCY", gen ? "--" : value);
        snprintf(value, sizeof(value), "%lu", (unsigned long)st->dma_rx_underruns);
        wide_field(1, 2, "UNDERRUN", value);
        snprintf(value, sizeof(value), "%lu", (unsigned long)st->dma_rx_overruns);
        wide_field(1, 3, "OVERRUN", value);
        if (gen) {
            snprintf(value, sizeof(value), "%.0fHz %.0fdB %s", (double)sg->freq_hz,
                     (double)sg->level_dbfs, siggen_ch_short(sg->channel));
            wide_field(1, 4, "SG", value);
        } else wide_field(1, 4, "AUTO FS", cfg->auto_fs ? "ON" : "OFF");
    } else {
        const uint32_t sys = clock_get_hz(clk_sys);
        const uint32_t div = (qmi_hw->m[0].timing & QMI_M0_TIMING_CLKDIV_BITS) >> QMI_M0_TIMING_CLKDIV_LSB;
        const uint32_t up = to_ms_since_boot(get_absolute_time()) / 1000u;
        snprintf(value, sizeof(value), "%.1f MHz", sys / 1e6);
        wide_field(0, 0, "RP2350", value);
        wide_field(0, 1, "VREG SET", sys == DSPMAX_FB_SYS_CLOCK_HZ ? "1.20V" : DSPMAX_VREG_LABEL);
        snprintf(value, sizeof(value), "%.1f MHz /%u", div ? sys / 1e6 / div : 0.0, (unsigned)div);
        wide_field(0, 2, "FLASH", value);
        snprintf(value, sizeof(value), "%u / 520 KiB", (unsigned)(((uintptr_t)__bss_end__ - SRAM_BASE) / 1024));
        wide_field(0, 3, "STATIC", value);
        snprintf(value, sizeof(value), "%02u:%02u:%02u", (unsigned)(up/3600), (unsigned)(up/60%60), (unsigned)(up%60));
        wide_field(0, 4, "UPTIME", value);
        snprintf(value, sizeof(value), "%u%%", st->cpu_load_pct);
        wide_field(1, 0, "CPU", value);
        wide_meter(162, 16, 20, st->cpu_load_pct);
        wide_field(1, 1, "RELAY", st->relay_on ? "ACTIVE" : "MUTED");
        snprintf(value, sizeof(value), "%lu", (unsigned long)st->core1_timeouts);
        wide_field(1, 2, "C1 TIMEOUT", value);
        snprintf(value, sizeof(value), "%lu", (unsigned long)st->late_refills);
        wide_field(1, 3, "LATE DMA", value);
        snprintf(value, sizeof(value), "%lu", (unsigned long)event_log_count());
        wide_field(1, 4, "EVENTS", value);
    }
}

/* Persistent context beside the scrollable list. */
static void wide_sidebar(void) {
    dspmax_runtime_config_t cfg;
    audio_engine_status_t st;
    char value[24];
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    wide_divider(146);
    oled_text(g_oled, 154, 15, cfg.input_source == DSPMAX_INPUT_SIGGEN ? "GENERATOR" :
              st.rx_locked ? "INPUT LOCKED" : "WAITING FOR IN", 9, 0);
    snprintf(value, sizeof(value), "%u.%u kHz  %ux", (unsigned)(cfg.sample_rate_hz/1000),
             (unsigned)(cfg.sample_rate_hz/100%10), cfg.osr_factor);
    oled_draw_str(g_oled, 154, 25, value, false);
    oled_draw_str(g_oled, 154, 35, dac_short(cfg.dac_mode), false);
    oled_text(g_oled, 154, 45, cfg.vol_pot_enabled ? "POT + ENCODER" : "ENCODER", 9, 0);
    snprintf(value, sizeof(value), "%u%%", st.cpu_load_pct);
    oled_text(g_oled, 154, 55, "CPU", 9, 0);
    wide_meter(178, 56, 16, st.cpu_load_pct);
    oled_draw_str(g_oled, 229, 55, value, false);
}
#endif

static void oled_render_home(void) {
    dspmax_runtime_config_t cfg;
    audio_engine_status_t   st;
    siggen_config_t         sg;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    audio_engine_get_siggen_config(&sg);

#ifdef DSPMAX_SSD1322
    oled_clear(g_oled);
    wide_status(&cfg, &st, &sg);
#else
    char line[36];
    char vol_str[16];
    format_vol_header(vol_str, sizeof(vol_str));
    oled_clear(g_oled);

    /* Invertierte Titelzeile: Seite + Status links, Lautstaerke immer rechts oben */
    oled_fill_rect(g_oled, 0u, 0u, OLED_WIDTH, 10u, true);
    const char *badge = (cfg.input_source == DSPMAX_INPUT_SIGGEN) ? "GEN " :
                        (st.rx_locked ? "LOCK" : "WAIT");
    snprintf(line, sizeof(line), "DSP %u/3 %s %7s",
             (unsigned)(g_home_page + 1u), badge, vol_str);
    oled_draw_str(g_oled, 1u, 1u, line, true);

    if (g_home_page == 0u) {
        if (cfg.input_source == DSPMAX_INPUT_SIGGEN) {
            snprintf(line, sizeof(line), "GEN: %-16s", siggen_wave_short(sg.wave));
        } else {
            snprintf(line, sizeof(line), "IN : %-16s", input_name(cfg.input_source));
        }
        oled_draw_str(g_oled, 0u, 12u, line, false);

        snprintf(line, sizeof(line), "FLT: %-16s", cfg.osr_factor == DSPMAX_OSR_1X ? "NOS (1x)" : filter_short(cfg.filter_mode));
        oled_draw_str(g_oled, 0u, 22u, line, false);

        snprintf(line, sizeof(line), "DAC: %-16s", dac_short(cfg.dac_mode));
        oled_draw_str(g_oled, 0u, 32u, line, false);

        snprintf(line, sizeof(line), "FS : %uk %ux %ub",
                 (unsigned)((cfg.sample_rate_hz / 1000u) & 0xFFu),
                 (unsigned)(cfg.osr_factor & 0xFu),
                 (unsigned)(cfg.output_bits & 0x3Fu));
        oled_draw_str(g_oled, 0u, 42u, line, false);

        snprintf(line, sizeof(line), "NS:%-3s D:%-2s SL:%s",
                 shaper_short(cfg.shaper_order),
                 cfg.dither_enabled ? "ON" : "OF",
                 cfg.slew_limit ? "LIM" : "OFF");
        oled_draw_str(g_oled, 0u, 54u, line, false);
    } else if (g_home_page == 1u) {
        const char *tcxo_lbl = (st.clk_family == DSPMAX_CLK_FAMILY_44K) ? "22.58M" : "24.58M";
        snprintf(line, sizeof(line), "TCXO:%s %s",
                 tcxo_lbl, st.ext_tcxo_detected ? "EXT" : "PLL");
        oled_draw_str(g_oled, 0u, 12u, line, false);

        snprintf(line, sizeof(line), "DMA:%lu/%u LAT:%.1fms",
                 (unsigned long)st.dma_rx_level,
                 (unsigned)st.dma_rx_capacity,
                 (double)st.latency_ms);
        oled_draw_str(g_oled, 0u, 22u, line, false);

        snprintf(line, sizeof(line), "%s:%+.0fppm CPU:%u%%",
                 (cfg.clk_mode == DSPMAX_CLK_SYNC_SLAVE) ? "SYNC" : "VCXO",
                 (double)st.vcxo_trim_ppm,
                 (unsigned)st.cpu_load_pct);
        oled_draw_str(g_oled, 0u, 32u, line, false);

        snprintf(line, sizeof(line), "UR:%lu OR:%lu A:%s",
                 (unsigned long)st.dma_rx_underruns,
                 (unsigned long)st.dma_rx_overruns,
                 cfg.auto_fs ? "ON" : "OF");
        oled_draw_str(g_oled, 0u, 42u, line, false);

        if (cfg.input_source == DSPMAX_INPUT_SIGGEN) {
            snprintf(line, sizeof(line), "SG:%.0fHz %.0fdB %s",
                     (double)sg.freq_hz, (double)sg.level_dbfs, siggen_ch_short(sg.channel));
        } else if (cfg.dem_mode != DSPMAX_DEM_OFF) {
            snprintf(line, sizeof(line), "DEM:%-6s %.1fk %s",
                     dem_short(cfg.dem_mode),
                     (double)(audio_engine_get_dem_hz() / 1000.0f),
                     (cfg.dem_spread == DSPMAX_DEM_SPREAD_SIN) ? "SIN" :
                     (cfg.dem_spread == DSPMAX_DEM_SPREAD_COS) ? "COS" : "");
        } else {
            snprintf(line, sizeof(line), "ExtMCLK:GPIO%u 3V3",
                     (unsigned)DSPMAX_EXT_MCLK_GPIN0_PIN);
        }
        oled_draw_str(g_oled, 0u, 54u, line, false);
    } else {
        /* Seite 3/3: RP2350 System-Info (Takt, VREG, Flash, SRAM, CPU, Relais, Uptime) */
        const uint32_t sys_hz    = clock_get_hz(clk_sys);
        const uint32_t qmi_div   = (qmi_hw->m[0].timing & QMI_M0_TIMING_CLKDIV_BITS)
                                   >> QMI_M0_TIMING_CLKDIV_LSB;
        const double   flash_mhz = (qmi_div > 0u) ? ((double)sys_hz / (double)qmi_div / 1e6) : 0.0;
        const uint32_t ram_kb    = (uint32_t)(((uintptr_t)__bss_end__ - (uintptr_t)SRAM_BASE) / 1024u);
        const uint32_t up_s      = to_ms_since_boot(get_absolute_time()) / 1000u;

        snprintf(line, sizeof(line), "SYS: %.1fMHz %s",
                 (double)sys_hz / 1e6,
                 (sys_hz >= DSPMAX_SYS_CLOCK_HZ) ? DSPMAX_VREG_LABEL : "1.20V");
        oled_draw_str(g_oled, 0u, 12u, line, false);

        snprintf(line, sizeof(line), "FLS: %.1fMHz (/%lu)",
                 flash_mhz, (unsigned long)qmi_div);
        oled_draw_str(g_oled, 0u, 22u, line, false);

        snprintf(line, sizeof(line), "RAM: %lu / 520 KB", (unsigned long)ram_kb);
        oled_draw_str(g_oled, 0u, 32u, line, false);

        snprintf(line, sizeof(line), "CPU: %u%%  REL:%s",
                 (unsigned)st.cpu_load_pct, st.relay_on ? "ON" : "OFF");
        oled_draw_str(g_oled, 0u, 42u, line, false);

        snprintf(line, sizeof(line), "UP : %02lu:%02lu:%02lu",
                 (unsigned long)((up_s / 3600u) % 100u),
                 (unsigned long)((up_s / 60u) % 60u),
                 (unsigned long)(up_s % 60u));
        oled_draw_str(g_oled, 0u, 54u, line, false);
    }

#endif
    oled_flush(g_oled);
}

static void oled_render_menu(void) {
    const uint8_t count = menu_item_count(g_state);
    /* Scroll-Fenster nachfuehren, damit g_cursor immer sichtbar bleibt */
    if (g_cursor < g_scroll) {
        g_scroll = g_cursor;
    } else if (g_cursor >= (uint8_t)(g_scroll + OLED_VISIBLE_ROWS)) {
        g_scroll = (uint8_t)(g_cursor - OLED_VISIBLE_ROWS + 1u);
    }

    oled_clear(g_oled);

#ifdef DSPMAX_SSD1322
    char badge[12];
    snprintf(badge, sizeof(badge), "%u/%u", g_cursor + 1u, (unsigned)count);
    wide_header(menu_title(g_state), badge);
    wide_sidebar();
#else
    char line[36], vol_str[16];
    format_vol_header(vol_str, sizeof(vol_str));
    oled_fill_rect(g_oled, 0u, 0u, OLED_WIDTH, 10u, true);
    snprintf(line, sizeof(line), "%-13.13s %7s", menu_title(g_state), vol_str);
    oled_draw_str(g_oled, 1u, 1u, line, true);

#endif
    /* Bis zu 5 sichtbare Menuezeilen rendern */
    for (uint8_t row = 0u; row < OLED_VISIBLE_ROWS; ++row) {
        const uint8_t idx = (uint8_t)(g_scroll + row);
        if (idx >= count) {
            break;
        }
        const uint8_t y   = (uint8_t)(OLED_ROW_START_Y + (row * OLED_ROW_PITCH_Y));
        const bool    sel = (idx == g_cursor);

        char lbl[24];
        menu_item_label(g_state, idx, lbl, sizeof(lbl));
        if (sel) {
            oled_fill_rect(g_oled, 0u, (uint8_t)(y - 1u), OLED_WIDTH == 256 ? 143 : OLED_WIDTH, 9u, true);
        }
        oled_draw_str(g_oled, 2u, y, lbl, sel);
    }

    oled_flush(g_oled);
}

static void print_uart_pinout(void) {
    dspmax_runtime_config_t cfg;
    audio_engine_status_t   st;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    const bool bal_4pin   = (cfg.dac_mode == DSPMAX_DAC_TDA1541_SIM_BAL);
    const bool dem_active = (cfg.dem_mode != DSPMAX_DEM_OFF);
    const bool is_44k     = (tcxo_family_for_fs(cfg.sample_rate_hz) == DSPMAX_CLK_FAMILY_44K);
    const float mclk_mhz  = is_44k ? 11.2896f : 12.2880f;

    const char *left_fn  = "DOL (Left Data)";
    const char *right_fn  = "DOR (Right Data)";
    const char *gp14_fn = "BCKO (Bit Clock)";
    const char *gp15_fn = "WCKO / LE";

    if (cfg.dac_mode == DSPMAX_DAC_TDA1387_BAL) {
        left_fn  = "DATA_L (+L / !L I2S)";
        right_fn  = "DATA_R (+R / !R I2S)";
        gp14_fn = "BCK (32*OSR*Fs)";
        gp15_fn = "WS (OSR*Fs)";
    } else if (cfg.dac_mode == DSPMAX_DAC_TDA1541_SIM) {
        left_fn  = "DATA_L (16b OffBin)";
        right_fn  = "DATA_R (16b OffBin)";
        gp14_fn = "BCK";
        gp15_fn = "LE (Latch Enable)";
    } else if (cfg.dac_mode == DSPMAX_DAC_TDA1541_SIM_BAL) {
        left_fn  = "+DATA_L (16b OffBin)";
        right_fn  = "+DATA_R (16b OffBin)";
        gp14_fn = "BCK";
        gp15_fn = "LE (Latch Enable)";
    } else if (cfg.dac_mode == DSPMAX_DAC_TDA1541_STAG) {
        left_fn  = "DATA_L (Staggered)";
        right_fn  = "DATA_R (Staggered)";
        gp14_fn = "BCK";
        gp15_fn = "LE (Latch Enable)";
    } else if (cfg.dac_mode == DSPMAX_DAC_TDA1540) {
        left_fn  = "DATA_L (14b OffBin)";
        right_fn  = "DATA_R (14b OffBin)";
        gp14_fn = "CL (Bit Clock)";
        gp15_fn = "LE (Latch Enable)";
    }

    printf("\n=== DSPMax Pico 2 Pinout [%s] ===\n", dac_short(cfg.dac_mode));
    printf("  -- DAC Output --\n");
    printf("  P21 | GP16 : %s\n", left_fn);
    printf("  P22 | GP17 : %s\n", right_fn);
    printf("  P19 | GP14 : %s\n", gp14_fn);
    printf("  P20 | GP15 : %s\n", gp15_fn);
    printf("  P17 | GP13 : MCLK OUT (%.4f MHz) [%s]\n",
           (double)mclk_mhz, cfg.mclk_out_enabled ? "ON" : "OFF");
    printf("  P24 | GP18 : %s\n", bal_4pin   ? "!DATA_L (Balanced Inv)" : "UNUSED (LOW)");
    printf("  P25 | GP19 : %s\n", bal_4pin   ? "!DATA_R (Balanced Inv)" : "UNUSED (LOW)");
    printf("  P11 | GP8  : %s\n", dem_active ? "DEM Clock A (TDA1541)"  : "DEM A (OFF)");
    printf("  P12 | GP9  : %s\n", dem_active ? "DEM Clock B (TDA1541)"  : "DEM B (OFF)");
    printf("  -- Audio Input & Dual-TCXO --\n");
    printf("  P14 | GP10 : I2S DATA IN (Slave)\n");
    printf("  P15 | GP11 : I2S BCK IN\n");
    printf("  P16 | GP12 : I2S LRCLK IN (+Auto-Fs)\n");
    printf("  P10 | GP7  : S/PDIF RX (reserved)\n");
    if (cfg.clk_source == DSPMAX_CLK_SRC_INTERNAL) {
        printf("  P27 | GP21 : TCXO 44.1k OE [OFF (INT PLL)]\n");
        printf("  P29 | GP22 : TCXO 48.0k OE [OFF (INT PLL)]\n");
        printf("  P26 | GP20 : EXT MCLK IN (GPIN0) [UNUSED - INT PLL]\n");
    } else {
        printf("  P27 | GP21 : TCXO 44.1k OE (22.5792M) [%s]\n", is_44k ? "ACTIVE" : "OFF");
        printf("  P29 | GP22 : TCXO 48.0k OE (24.5760M) [%s]\n", is_44k ? "OFF" : "ACTIVE");
        printf("  P26 | GP20 : EXT MCLK IN (GPIN0) [%s]\n",
               st.ext_tcxo_detected ? "OK" : "no signal -> Int-PLL");
    }
    printf("  -- Controls & Interfaces --\n");
#ifdef DSPMAX_SSD1322
    printf("  P06 | GP4  : OLED SDIN (3SPI)\n  P07 | GP5  : OLED SCLK\n");
#else
    printf("  P06 | GP4  : OLED I2C0 SDA (0x3C)\n");
    printf("  P07 | GP5  : OLED I2C0 SCL\n");
#endif
    printf("  P01 | GP0  : UART0 TX (115200 8N1)\n");
    printf("  P02 | GP1  : UART0 RX\n");
    printf("  P31 | GP26 : Encoder A\n");
    printf("  P32 | GP27 : Encoder B\n");
    printf("  P05 | GP3  : Encoder Pushbutton\n");
    printf("  P34 | GP28 : Volume Pot 10k lin (ADC2) [%s]\n",
           cfg.vol_pot_enabled ? "ON" : "OFF (Encoder only)");
    printf("  -- Relay / Spare / Board / Power --\n");
    printf("  P04 | GP2  : Hardware Mute Relay [%s]\n",
           st.relay_on ? "ON (HIGH)" : "MUTE (LOW)");
#ifdef DSPMAX_SSD1322
    printf("  P09 | GP6  : OLED RESET# (CS# grounded)\n");
#else
    printf("  P09 | GP6  : FREE (25/26 header GPIOs used)\n");
#endif
    printf("  INT | GP25 : On-board LED (CPU load heartbeat)\n");
    printf("  GND : P03, P08, P13, P18, P23, P28, P33(AGND), P38\n");
    printf("  PWR : P35=ADC_VREF, P36=3V3(OUT), P39=VSYS, P40=VBUS\n\n");
}

static void oled_render_pinout(void) {
    dspmax_runtime_config_t cfg;
    audio_engine_status_t   st;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    const bool bal_4pin   = (cfg.dac_mode == DSPMAX_DAC_TDA1541_SIM_BAL);
    const bool dem_active = (cfg.dem_mode != DSPMAX_DEM_OFF);
    const bool is_44k     = (tcxo_family_for_fs(cfg.sample_rate_hz) == DSPMAX_CLK_FAMILY_44K);
    const char *mclk_lbl  = cfg.mclk_out_enabled
                                ? (is_44k ? "MCLK 11.29M" : "MCLK 12.29M")
                                : "MCLK OFF";

    oled_clear(g_oled);
    char hdr[32];
    const char *rows[5] = { "", "", "", "", "" };
    char dyn[5][28];

    if (g_pinout_page == 0u) {
        const uint32_t out_fs = cfg.sample_rate_hz * (uint32_t)cfg.osr_factor;
        snprintf(hdr, sizeof(hdr), "PIN 1/5:%-13.13s", dac_short(cfg.dac_mode));
        if (cfg.dac_mode == DSPMAX_DAC_TDA1387_BAL) {
            const float bck_mhz = (float)(out_fs * 32u) / 1000000.0f;
            const float ws_khz  = (float)out_fs / 1000.0f;
            snprintf(dyn[0], sizeof(dyn[0]), "P21 GP16:DATA_L +/!");
            snprintf(dyn[1], sizeof(dyn[1]), "P22 GP17:DATA_R +/!");
            snprintf(dyn[2], sizeof(dyn[2]), "P19 GP14:BCK %.2fM", (double)bck_mhz);
            snprintf(dyn[3], sizeof(dyn[3]), "P20 GP15:WS %.1fk",  (double)ws_khz);
            snprintf(dyn[4], sizeof(dyn[4]), "P17 GP13:%s", mclk_lbl);
        } else if (bal_4pin) {
            snprintf(dyn[0], sizeof(dyn[0]), "P21/22  :+DATA L/R");
            snprintf(dyn[1], sizeof(dyn[1]), "P24/25  :!DATA L/R");
            snprintf(dyn[2], sizeof(dyn[2]), "P19/20  :BCK / LE");
            snprintf(dyn[3], sizeof(dyn[3]), "P11/12  :DEM %s", dem_active ? "A/B ON" : "OFF");
            snprintf(dyn[4], sizeof(dyn[4]), "P17 GP13:%s", mclk_lbl);
        } else if (cfg.dac_mode == DSPMAX_DAC_TDA1541_SIM ||
                   cfg.dac_mode == DSPMAX_DAC_TDA1541_STAG) {
            snprintf(dyn[0], sizeof(dyn[0]), "P21/22  :DATA L / R");
            snprintf(dyn[1], sizeof(dyn[1]), "P19 GP14:BCK");
            snprintf(dyn[2], sizeof(dyn[2]), "P20 GP15:LE");
            snprintf(dyn[3], sizeof(dyn[3]), "P11/12  :DEM %s", dem_active ? "A/B ON" : "OFF");
            snprintf(dyn[4], sizeof(dyn[4]), "P17 GP13:%s", mclk_lbl);
        } else if (cfg.dac_mode == DSPMAX_DAC_TDA1540) {
            snprintf(dyn[0], sizeof(dyn[0]), "P21/22  :DATA L/R 14");
            snprintf(dyn[1], sizeof(dyn[1]), "P19 GP14:CL (BCK)");
            snprintf(dyn[2], sizeof(dyn[2]), "P20 GP15:LE");
            snprintf(dyn[3], sizeof(dyn[3]), "P17 GP13:%s", mclk_lbl);
            snprintf(dyn[4], sizeof(dyn[4]), "P11/12  :DEM %s", dem_active ? "ON" : "OFF");
        } else {
            snprintf(dyn[0], sizeof(dyn[0]), "P21 GP16:DOL (%ub)", (unsigned)cfg.output_bits);
            snprintf(dyn[1], sizeof(dyn[1]), "P22 GP17:DOR (%ub)", (unsigned)cfg.output_bits);
            snprintf(dyn[2], sizeof(dyn[2]), "P19 GP14:BCKO (%ux)", (unsigned)cfg.osr_factor);
            snprintf(dyn[3], sizeof(dyn[3]), "P20 GP15:WCKO / LE");
            snprintf(dyn[4], sizeof(dyn[4]), "P17 GP13:%s", mclk_lbl);
        }
        for (uint8_t i = 0u; i < 5u; ++i) rows[i] = dyn[i];
    } else if (g_pinout_page == 1u) {
        const bool is_i2s = (cfg.input_source == DSPMAX_INPUT_I2S_SLAVE);
        snprintf(hdr, sizeof(hdr), "PIN 2/5: IN & CLK");
        snprintf(dyn[0], sizeof(dyn[0]), "P14/15  :%cI2S D/BCK", is_i2s ? '*' : ' ');
        snprintf(dyn[1], sizeof(dyn[1]), "P16 GP12:%cI2S LRCLK", is_i2s ? '*' : ' ');
        snprintf(dyn[2], sizeof(dyn[2]), "P10 GP7 :%cSPDIF res",
                 (cfg.input_source == DSPMAX_INPUT_SPDIF) ? '*' : ' ');
        if (cfg.clk_source == DSPMAX_CLK_SRC_INTERNAL) {
            snprintf(dyn[3], sizeof(dyn[3]), "P27/29  :TCXO OFF");
            snprintf(dyn[4], sizeof(dyn[4]), "P26 GP20:UNUSED(PLL)");
        } else {
            snprintf(dyn[3], sizeof(dyn[3]), "P27/29  :TCXO %s", is_44k ? "*44/48" : "44/*48");
            snprintf(dyn[4], sizeof(dyn[4]), "P26 GP20:EXT MCLK %s",
                     st.ext_tcxo_detected ? "OK" : "--");
        }
        for (uint8_t i = 0u; i < 5u; ++i) rows[i] = dyn[i];
    } else if (g_pinout_page == 2u) {
        snprintf(hdr, sizeof(hdr), "PIN 3/5: UI & CTRL");
#ifdef DSPMAX_SSD1322
        rows[0] = "P06/07  :OLED DIN/CK";
#else
        rows[0] = "P06/07  :OLED SDA/SC";
#endif
        rows[1] = "P01/02  :UART TX/RX";
        rows[2] = "P31/32  :ENC A / B";
        rows[3] = "P05 GP3 :ENC BUTTON";
        snprintf(dyn[4], sizeof(dyn[4]), "P34 GP28:%s",
                 cfg.vol_pot_enabled ? "POT ADC2 ON" : "POT OFF(ENC)");
        rows[4] = dyn[4];
    } else if (g_pinout_page == 3u) {
        snprintf(hdr, sizeof(hdr), "PIN 4/5: AUX & RELAY");
        snprintf(dyn[0], sizeof(dyn[0]), "P04 GP2 :RELAY %s", st.relay_on ? "ON" : "MUTE");
        snprintf(dyn[1], sizeof(dyn[1]), "P11/12  :DEM %s", dem_active ? "ACTIVE" : "OFF");
        snprintf(dyn[2], sizeof(dyn[2]), "P24/25  :!D %s",  bal_4pin   ? "ACTIVE" : "OFF");
#ifdef DSPMAX_SSD1322
        snprintf(dyn[3], sizeof(dyn[3]), "P09 GP6 :OLED RESET");
#else
        snprintf(dyn[3], sizeof(dyn[3]), "P09 GP6 :FREE (SPARE)");
#endif
        snprintf(dyn[4], sizeof(dyn[4]), "INT GP25:LED CPU LOAD");
        for (uint8_t i = 0u; i < 5u; ++i) rows[i] = dyn[i];
    } else {
        snprintf(hdr, sizeof(hdr), "PIN 5/5: PWR & GND");
        rows[0] = "P36:3V3  P35:ADC_VRF";
        rows[1] = "P39:VSYS P40:VBUS";
#ifdef DSPMAX_SSD1322
        rows[2] = "USED:26/26 HEADER IO";
#else
        rows[2] = "USED:25/26 HEADER IO";
#endif
        rows[3] = "GND:3,8,13,18,23,28";
        rows[4] = "GND:P33(AGND), P38";
    }

#ifdef DSPMAX_SSD1322
    wide_header(hdr, "");
    wide_sidebar();
#else
    oled_fill_rect(g_oled, 0u, 0u, OLED_WIDTH, 10u, true);
    oled_draw_str(g_oled, 1u, 1u, hdr, true);
#endif
    for (uint8_t row = 0u; row < OLED_VISIBLE_ROWS; ++row) {
        const uint8_t y = (uint8_t)(OLED_ROW_START_Y + (row * OLED_ROW_PITCH_Y));
#ifdef DSPMAX_SSD1322
        char clipped[24];
        snprintf(clipped, sizeof(clipped), "%.23s", rows[row]);
        oled_draw_str(g_oled, 2u, y, clipped, false);
#else
        oled_draw_str(g_oled, 2u, y, rows[row], false);
#endif
    }
    oled_flush(g_oled);
}

static void do_save_config(void) {
    dspmax_runtime_config_t cfg;
    volume_pot_cal_t        pcal;
    audio_engine_status_t   st;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    volume_pot_get_cal(g_vol_pot, &pcal);

    const bool user_muted = st.muted;
    if (!audio_engine_flash_guard(true)) {
        audio_engine_flash_guard(false);
        audio_engine_set_mute(user_muted);
        printf("ERROR: Core 1 still busy, flash unchanged.\n");
        return;
    }
    const bool ok = config_store_save(&cfg, &pcal);
    audio_engine_flash_guard(false);
    audio_engine_set_mute(user_muted);

    if (ok) {
        event_log_push(EVT_INFO, EVT_CFG_SAVED, 0u);
        printf("OK: Configuration & pot calibration saved to Flash (verified).\n");
    } else {
        event_log_push(EVT_ERR, EVT_CFG_SAVED, 1u);
        printf("ERROR: Flash save failed (read-back mismatch).\n");
    }
    g_oled_dirty = true;
}

static void do_factory_reset(void) {
    audio_engine_status_t st;
    audio_engine_get_status(&st);
    const bool user_muted = st.muted;
    if (!audio_engine_flash_guard(true)) {
        audio_engine_flash_guard(false);
        audio_engine_set_mute(user_muted);
        printf("ERROR: Core 1 still busy, flash unchanged.\n");
        return;
    }
    (void)config_store_factory_reset();
    audio_engine_flash_guard(false);
    audio_engine_set_mute(user_muted);

    volume_pot_cal_reset(g_vol_pot);
    event_log_push(EVT_WARN, EVT_CFG_RESET, 0u);
    printf("OK: Factory reset complete (Flash erased, reboot recommended).\n");
    g_oled_dirty = true;
}

static void oled_render_events(void) {
    oled_clear(g_oled);
    const uint32_t total = event_log_count();
    char hdr[28];
    snprintf(hdr, sizeof(hdr), "EVENTS (%lu)", (unsigned long)total);
#ifdef DSPMAX_SSD1322
    wide_header(hdr, "");
    wide_sidebar();
#else
    oled_fill_rect(g_oled, 0u, 0u, OLED_WIDTH, 10u, true);
    oled_draw_str(g_oled, 1u, 1u, hdr, true);
#endif

    if (total == 0u) {
        oled_draw_str(g_oled, 2u, OLED_ROW_START_Y, "(no entries)", false);
    } else {
        for (uint8_t row = 0u; row < OLED_VISIBLE_ROWS; ++row) {
            const uint32_t idx = (uint32_t)g_scroll + (uint32_t)row;
            if (idx >= total) {
                break;
            }
            event_entry_t e;
            if (event_log_get_recent(idx, &e)) {
                char line[24];
                event_log_format_short(&e, line, sizeof(line));
                const uint8_t y = (uint8_t)(OLED_ROW_START_Y + (row * OLED_ROW_PITCH_Y));
                oled_draw_str(g_oled, 2u, y, line, false);
            }
        }
    }
    oled_flush(g_oled);
}

static void oled_render_now(void) {
    if (!g_oled || !g_oled->present) {
        return;
    }
    if (g_state == MENU_STATE_IDLE) {
        oled_render_home();
    } else if (g_state == MENU_STATE_PINOUT) {
        oled_render_pinout();
    } else if (g_state == MENU_STATE_EVENTS) {
        oled_render_events();
    } else {
        oled_render_menu();
    }
    g_oled_dirty = false;
}

/* ============================================================================
 * Zustandsuebergaenge & Aktionsausfuehrung (gemeinsam fuer Encoder & USART)
 * ============================================================================ */
static void menu_transition(menu_state_t next, bool echo_uart) {
    g_state            = next;
    g_cursor           = 0u;
    g_scroll           = 0u;
    g_vol_edit_mode    = false;
    g_siggen_edit_mode = 0u;
    g_oled_dirty       = true;
    if (echo_uart) {
        print_uart_menu(g_state);
    }
}

static void menu_go_back(bool echo_uart) {
    if (g_state == MENU_STATE_SIGGEN_PARAMS) {
        menu_transition(MENU_STATE_SIGGEN, echo_uart);
    } else if (g_state == MENU_STATE_MAIN || g_state == MENU_STATE_IDLE) {
        menu_transition(MENU_STATE_IDLE, echo_uart);
    } else {
        menu_transition(MENU_STATE_MAIN, echo_uart);
    }
}

static void apply_osr_with_feedback(uint8_t osr) {
    if (audio_engine_set_osr(osr)) {
        printf("OK: Oversampling = %ux\n", (unsigned)osr);
    } else {
        dspmax_runtime_config_t cfg;
        audio_engine_get_config(&cfg);
        printf("Rejected: %ux OSR > limit for %s @ %lu Hz (max %ux)\n",
               (unsigned)osr, dac_short(cfg.dac_mode), (unsigned long)cfg.sample_rate_hz,
               (unsigned)audio_engine_max_osr_for(cfg.dac_mode, cfg.sample_rate_hz));
    }
    g_oled_dirty = true;
}

static void apply_dac_with_feedback(dspmax_dac_mode_t mode) {
    dspmax_runtime_config_t before, after;
    audio_engine_get_config(&before);
    audio_engine_set_dac_mode(mode);
    audio_engine_get_config(&after);
    printf("OK: DAC = %s (%u-bit, %ux OSR)\n",
           dac_short(after.dac_mode), (unsigned)after.output_bits, (unsigned)after.osr_factor);
    if (after.osr_factor != before.osr_factor) {
        printf("Note: OSR automatically clamped from %ux to %ux (BCK limit).\n",
               (unsigned)before.osr_factor, (unsigned)after.osr_factor);
    }
    g_oled_dirty = true;
}

static void apply_bits_with_feedback(uint8_t bits) {
    if (audio_engine_set_output_bits(bits)) {
        printf("OK: Word width = %u-bit\n", (unsigned)bits);
    } else {
        dspmax_runtime_config_t cfg;
        audio_engine_get_config(&cfg);
        printf("Rejected: %u-bit > DAC limit (%u-bit for %s)\n",
               (unsigned)bits, (unsigned)audio_engine_max_bits_for(cfg.dac_mode), dac_short(cfg.dac_mode));
    }
    g_oled_dirty = true;
}

static void apply_dither_with_feedback(bool enabled) {
    audio_engine_set_dither(enabled);
    dspmax_runtime_config_t cfg;
    audio_engine_get_config(&cfg);
    printf("%s\n", (!enabled && cfg.dither_enabled)
                       ? "Note: TPDF dither stays ON for 2nd-order shaper."
                       : (cfg.dither_enabled ? "OK: Dither = ON" : "OK: Dither = OFF"));
    g_oled_dirty = true;
}

static void apply_shaper_with_feedback(uint8_t order) {
    audio_engine_set_shaper_order(order);
    printf("OK: Shaper = %s%s\n", shaper_short(order),
           (order >= DSPMAX_SHAPER_2ND) ? " (TPDF ON)" : "");
    g_oled_dirty = true;
}

static void apply_slew_with_feedback(bool limited) {
    audio_engine_set_slew_limit(limited);
    printf("OK: PIO Slew = %s\n",
           limited ? "LIM (SLOW, 2mA Data / 4mA Clock)" : "OFF (FAST, 12mA Max)");
    g_oled_dirty = true;
}

static void apply_dem_with_feedback(dspmax_dem_mode_t mode) {
    audio_engine_set_dem_mode(mode);
    printf("OK: DEM Clock = %s (%.2f kHz, GPIO%u/%u)\n",
           dem_short(mode), (double)(audio_engine_get_dem_hz() / 1000.0f),
           (unsigned)DSPMAX_DEM_OUT1_PIN, (unsigned)DSPMAX_DEM_OUT2_PIN);
    g_oled_dirty = true;
}

static void apply_dem_spread_with_feedback(dspmax_dem_spread_t spread) {
    audio_engine_set_dem_spread(spread);
    printf("OK: Spread-DEM = %s (+/-10 Hz)\n", dem_spread_short(spread));
    g_oled_dirty = true;
}

/* Executes item `idx` (0-based) in the current menu state */
static void menu_activate_item(uint8_t idx, bool echo_uart) {
    const uint8_t last = (uint8_t)(menu_item_count(g_state) - 1u);
    if (idx >= last) {
        menu_go_back(echo_uart);
        return;
    }

    switch (g_state) {
        case MENU_STATE_MAIN: {
            static const menu_state_t k_sub[11] = {
                MENU_STATE_INPUT, MENU_STATE_VOLUME, MENU_STATE_SIGGEN,
                MENU_STATE_SAMPLERATE, MENU_STATE_OSR, MENU_STATE_FILTER,
                MENU_STATE_AUDIO_OPTS, MENU_STATE_DAC, MENU_STATE_CLOCKING,
                MENU_STATE_DEM, MENU_STATE_SLEW
            };
            if (idx < 11u) {
                menu_transition(k_sub[idx], echo_uart);
            } else if (idx == 11u) {
                g_pinout_page = 0u;
                g_state       = MENU_STATE_PINOUT;
                g_oled_dirty  = true;
                if (echo_uart) {
                    print_uart_pinout();
                }
            } else if (idx == 12u) {
                event_log_clear_alert();
                g_scroll     = 0u;
                g_state      = MENU_STATE_EVENTS;
                g_oled_dirty = true;
                if (echo_uart) {
                    event_log_print_uart();
                }
            } else if (idx == 13u) {
                do_save_config();
                menu_transition(MENU_STATE_MAIN, echo_uart);
            } else {
                print_uart_status();
                menu_transition(MENU_STATE_IDLE, false);
            }
            break;
        }

        case MENU_STATE_INPUT:
            audio_engine_set_input((dspmax_input_source_t)idx);
            printf("OK: Input = %s\n", input_name((dspmax_input_source_t)idx));
            menu_transition(MENU_STATE_MAIN, echo_uart);
            break;

        case MENU_STATE_VOLUME: {
            dspmax_runtime_config_t cfg;
            audio_engine_status_t   st;
            audio_engine_get_config(&cfg);
            audio_engine_get_status(&st);

            if (idx == 0u) {
                if (!echo_uart) {
                    g_vol_edit_mode = !g_vol_edit_mode;
                } else {
                    printf("Volume: %u%% (%.1f dB) - use 'vol <0..100|dim|mute|max>'\n",
                           (unsigned)cfg.volume_step, (double)audio_engine_get_volume_db());
                }
            } else if (idx == 1u) {
                audio_engine_set_mute(!st.muted);
                printf("OK: Soft-Mute = %s\n", !st.muted ? "ON" : "OFF");
            } else if (idx == 2u) {
                if (!g_vol_dim_active) {
                    g_vol_dim_prev_step = cfg.volume_step;
                    if (cfg.volume_step > 0u) {
                        audio_engine_set_volume_db(audio_engine_get_volume_db() - 20.0f);
                    }
                    g_vol_dim_active = true;
                    printf("OK: Volume Dim (-20 dB) = ON (%u%%, %.1f dB)\n",
                           (unsigned)audio_engine_get_volume_step(),
                           (double)audio_engine_get_volume_db());
                } else {
                    audio_engine_set_volume_step(g_vol_dim_prev_step);
                    g_vol_dim_active = false;
                    printf("OK: Volume Dim = OFF (%u%%, %.1f dB)\n",
                           (unsigned)audio_engine_get_volume_step(),
                           (double)audio_engine_get_volume_db());
                }
            } else if (idx == 3u) {
                const bool next = !cfg.vol_pot_enabled;
                audio_engine_set_vol_pot_enabled(next);
                if (g_vol_pot) {
                    volume_pot_set_enabled(g_vol_pot, next);
                }
                printf("OK: Volume Source = %s\n", next ? "Pot+Encoder" : "Encoder Only");
            } else if (idx == 4u) {
                const dspmax_vol_curve_t next = (dspmax_vol_curve_t)(((uint8_t)cfg.vol_curve + 1u) % 3u);
                audio_engine_set_vol_curve(next);
                printf("OK: Volume Curve = %s (%.1f dB @ %u%%)\n",
                       vol_curve_short(next),
                       (double)audio_engine_get_volume_db(),
                       (unsigned)audio_engine_get_volume_step());
            } else if (idx == 5u) {
                const dspmax_pot_flt_t next = (dspmax_pot_flt_t)(((uint8_t)cfg.vol_pot_filter + 1u) % 3u);
                audio_engine_set_vol_pot_filter(next);
                if (g_vol_pot) {
                    volume_pot_set_filter_mode(g_vol_pot, (uint8_t)next);
                }
                printf("OK: Pot Filter = %s\n", pot_flt_short(next));
            } else if (idx == 6u) {
                const uint8_t next = (cfg.vol_ramp_ms == 12u) ? 25u :
                                     ((cfg.vol_ramp_ms == 25u) ? 50u : 12u);
                (void)audio_engine_set_vol_ramp_ms(next);
                printf("OK: Volume Ramp = %u ms\n", (unsigned)next);
            }
            g_oled_dirty = true;
            if (echo_uart) {
                print_uart_menu(MENU_STATE_VOLUME);
            }
            break;
        }

        case MENU_STATE_FILTER:
            audio_engine_set_filter(filter_profiles[idx].id);
            printf("OK: Filter = %s\n", filter_profiles[idx].label);
            menu_transition(MENU_STATE_MAIN, echo_uart);
            break;

        case MENU_STATE_DAC:
            apply_dac_with_feedback((dspmax_dac_mode_t)idx);
            menu_transition(MENU_STATE_MAIN, echo_uart);
            break;

        case MENU_STATE_AUDIO_OPTS:
            if (idx < 5u) {
                apply_bits_with_feedback(k_word_bits[idx]);
            } else if (idx == 5u || idx == 6u) {
                apply_dither_with_feedback(idx == 5u);
            } else if (idx >= 7u && idx <= 9u) {
                apply_shaper_with_feedback((uint8_t)(idx - 7u));
            } else if (idx == 10u) {
                dspmax_runtime_config_t cfg;
                audio_engine_get_config(&cfg);
                const dspmax_clk_mode_t next = (cfg.clk_mode == DSPMAX_CLK_ASYNC_VCXO)
                                                   ? DSPMAX_CLK_SYNC_SLAVE
                                                   : DSPMAX_CLK_ASYNC_VCXO;
                audio_engine_set_clk_mode(next);
                printf("OK: Clock Mode = %s\n",
                       (next == DSPMAX_CLK_SYNC_SLAVE) ? "SYNC (Integer)" : "ASYNC (Soft-VCXO)");
                g_oled_dirty = true;
            } else {
                audio_engine_status_t st;
                audio_engine_get_status(&st);
                audio_engine_set_mute(!st.muted);
                printf("OK: Soft-Mute = %s\n", !st.muted ? "ON" : "OFF");
                g_oled_dirty = true;
            }
            if (echo_uart) menu_transition(MENU_STATE_MAIN, true);
            break;

        case MENU_STATE_SAMPLERATE: {
            if (idx < 6u) {
                audio_engine_set_sample_rate(k_sample_rates[idx]);
                dspmax_runtime_config_t after;
                audio_engine_get_config(&after);
                printf("OK: Fs = %lu Hz (OSR = %ux, TCXO = %s)\n",
                       (unsigned long)after.sample_rate_hz,
                       (unsigned)after.osr_factor,
                       (tcxo_family_for_fs(after.sample_rate_hz) == DSPMAX_CLK_FAMILY_44K)
                           ? "22.5792 MHz" : "24.5760 MHz");
                menu_transition(MENU_STATE_MAIN, echo_uart);
            } else {
                dspmax_runtime_config_t cfg;
                audio_engine_get_config(&cfg);
                audio_engine_set_auto_fs(!cfg.auto_fs);
                printf("OK: Auto-Fs = %s\n", !cfg.auto_fs ? "ON" : "OFF");
                g_oled_dirty = true;
                if (echo_uart) menu_transition(MENU_STATE_MAIN, true);
            }
            break;
        }

        case MENU_STATE_OSR: {
            apply_osr_with_feedback(k_osr_factors[idx]);
            menu_transition(MENU_STATE_MAIN, echo_uart);
            break;
        }

        case MENU_STATE_SIGGEN: {
            dspmax_runtime_config_t cfg;
            siggen_config_t         sg;
            audio_engine_get_config(&cfg);
            audio_engine_get_siggen_config(&sg);
            const bool          sg_on      = (cfg.input_source == DSPMAX_INPUT_SIGGEN &&
                                              sg.wave != SIGGEN_WAVE_OFF);
            const siggen_wave_t shown_wave = sg_on ? sg.wave : g_siggen_last_wave;

            if (idx == 0u) {
                if (sg_on) {
                    g_siggen_last_wave = sg.wave;
                    audio_engine_set_siggen_wave(SIGGEN_WAVE_OFF);
                    printf("OK: Signal Generator = OFF (Input = I2S-Slave)\n");
                } else {
                    audio_engine_set_siggen_wave(g_siggen_last_wave);
                    printf("OK: Signal Generator = ON (%s)\n", siggen_wave_short(g_siggen_last_wave));
                }
            } else if (idx == 1u) {
                const siggen_wave_t next = (siggen_wave_t)((((uint8_t)shown_wave) % 7u) + 1u);
                g_siggen_last_wave = next;
                if (sg_on) {
                    audio_engine_set_siggen_wave(next);
                }
                printf("OK: SigGen Wave = %s\n", siggen_wave_short(next));
            } else if (idx == 2u) {
                if (!echo_uart) {
                    g_siggen_edit_mode = (g_siggen_edit_mode == 1u) ? 0u : 1u;
                } else {
                    printf("SigGen Freq: %.0f Hz - use 'gen freq <Hz>'\n", (double)sg.freq_hz);
                }
            } else if (idx == 3u) {
                if (!echo_uart) {
                    g_siggen_edit_mode = (g_siggen_edit_mode == 2u) ? 0u : 2u;
                } else {
                    printf("SigGen Level: %.1f dBFS - use 'gen level <dBFS>'\n", (double)sg.level_dbfs);
                }
            } else if (idx == 4u) {
                const siggen_channel_t next = (siggen_channel_t)(((uint8_t)sg.channel + 1u) % 4u);
                audio_engine_set_siggen_channel(next);
                printf("OK: SigGen Ch = %s\n", siggen_ch_short(next));
            } else if (idx == 5u) {
                menu_transition(MENU_STATE_SIGGEN_PARAMS, echo_uart);
                break;
            }
            g_oled_dirty = true;
            if (echo_uart) {
                print_uart_menu(MENU_STATE_SIGGEN);
            }
            break;
        }

        case MENU_STATE_SIGGEN_PARAMS: {
            const siggen_preset_t *p = &k_siggen_presets[idx];
            if (p->kind == 0u) {
                audio_engine_set_siggen_freq(p->fval);
                printf("OK: SigGen Freq = %.0f Hz\n", (double)p->fval);
            } else {
                audio_engine_set_siggen_level_db(p->fval);
                printf("OK: SigGen Level = %.0f dBFS\n", (double)p->fval);
            }
            menu_transition(MENU_STATE_SIGGEN, echo_uart);
            break;
        }

        case MENU_STATE_DEM:
            if (idx < 7u) {
                apply_dem_with_feedback((dspmax_dem_mode_t)idx);
                menu_transition(MENU_STATE_MAIN, echo_uart);
            } else {
                dspmax_runtime_config_t cfg;
                audio_engine_get_config(&cfg);
                apply_dem_spread_with_feedback((dspmax_dem_spread_t)(((uint8_t)cfg.dem_spread + 1u) % 3u));
                if (echo_uart) menu_transition(MENU_STATE_MAIN, true);
            }
            break;

        case MENU_STATE_SLEW:
            apply_slew_with_feedback(idx != 0u);
            menu_transition(MENU_STATE_MAIN, echo_uart);
            break;

        case MENU_STATE_CLOCKING: {
            dspmax_runtime_config_t cfg;
            audio_engine_get_config(&cfg);
            if (idx == 0u) {
                const dspmax_clk_source_t next = (dspmax_clk_source_t)(((uint8_t)cfg.clk_source + 1u) % 3u);
                audio_engine_set_clk_source(next);
                printf("OK: Clock Source = %s\n", clk_src_short(next));
            } else if (idx == 1u) {
                const dspmax_clk_mode_t next = (cfg.clk_mode == DSPMAX_CLK_SYNC_SLAVE)
                                                   ? DSPMAX_CLK_ASYNC_VCXO : DSPMAX_CLK_SYNC_SLAVE;
                audio_engine_set_clk_mode(next);
                printf("OK: Clock Mode = %s\n",
                       (next == DSPMAX_CLK_SYNC_SLAVE) ? "SYNC Int" : "ASYNC VCXO");
            } else if (idx == 2u) {
                const dspmax_vcxo_bw_t next = (dspmax_vcxo_bw_t)(((uint8_t)cfg.vcxo_bw + 1u) % 3u);
                audio_engine_set_vcxo_bw(next);
                printf("OK: VCXO Bandwidth = %s\n", vcxo_bw_short(next));
            } else if (idx == 3u) {
                static const uint16_t k_fifo_presets[5] = { 64u, 128u, 256u, 1024u, 2048u };
                uint16_t next = 64u;
                for (uint32_t i = 0u; i < 5u; ++i) {
                    if (k_fifo_presets[i] == cfg.fifo_target_frames) {
                        next = k_fifo_presets[(i + 1u) % 5u];
                        break;
                    }
                }
                (void)audio_engine_set_fifo_target(next);
                audio_engine_status_t st;
                audio_engine_get_status(&st);
                printf("OK: RX-FIFO = %u frames (latency ~%.2f ms)\n",
                       (unsigned)next, (double)st.latency_ms);
            } else if (idx == 4u) {
                const bool next = !cfg.mclk_out_enabled;
                audio_engine_set_mclk_out(next);
                printf("OK: MCLK Output GP13 = %s\n", next ? "ON" : "OFF");
            } else if (idx == 5u) {
                const bool next = !cfg.auto_fs;
                audio_engine_set_auto_fs(next);
                printf("OK: Auto-Fs = %s\n", next ? "ON" : "OFF");
            } else if (idx == 6u) {
                const bool ok = audio_engine_rescan_tcxo();
                audio_engine_status_t st;
                audio_engine_get_status(&st);
                printf("TCXO Re-Scan: %s (%lu kHz)\n",
                       ok ? "EXT TCXO OK" : "Int-PLL active",
                       (unsigned long)st.measured_tcxo_khz);
            }
            g_oled_dirty = true;
            if (echo_uart) {
                print_uart_menu(MENU_STATE_CLOCKING);
            }
            break;
        }

        default:
            break;
    }
}

/* ============================================================================
 * Rotary Encoder Event Handling (Menu Navigation & Inline Volume Control)
 * ============================================================================ */
static void handle_encoder_event(rotary_event_t ev) {
    if (g_state == MENU_STATE_IDLE) {
        if (ev == ENC_EVENT_CW) {
            g_home_page  = (uint8_t)((g_home_page + 1u) % 3u);
            g_oled_dirty = true;
        } else if (ev == ENC_EVENT_CCW) {
            g_home_page  = (g_home_page == 0u) ? 2u : (uint8_t)(g_home_page - 1u);
            g_oled_dirty = true;
        } else if (ev == ENC_EVENT_PRESS_SHORT) {
            menu_transition(MENU_STATE_MAIN, false);
        } else if (ev == ENC_EVENT_PRESS_LONG) {
            audio_engine_status_t st;
            audio_engine_get_status(&st);
            audio_engine_set_mute(!st.muted);
            printf("OK: Soft-Mute = %s (Encoder)\n", !st.muted ? "ON" : "OFF");
            g_oled_dirty = true;
        }
        return;
    }

    if (g_state == MENU_STATE_PINOUT) {
        if (ev == ENC_EVENT_CW) {
            g_pinout_page = (uint8_t)((g_pinout_page + 1u) % 5u);
            g_oled_dirty  = true;
        } else if (ev == ENC_EVENT_CCW) {
            g_pinout_page = (g_pinout_page == 0u) ? 4u : (uint8_t)(g_pinout_page - 1u);
            g_oled_dirty  = true;
        } else if (ev == ENC_EVENT_PRESS_SHORT || ev == ENC_EVENT_PRESS_LONG) {
            menu_go_back(false);
        }
        return;
    }

    if (g_state == MENU_STATE_EVENTS) {
        const uint32_t total = event_log_count();
        if (total > OLED_VISIBLE_ROWS) {
            const uint8_t max_scroll = (uint8_t)(total - OLED_VISIBLE_ROWS);
            if (ev == ENC_EVENT_CW) {
                g_scroll     = (g_scroll >= max_scroll) ? 0u : (uint8_t)(g_scroll + 1u);
                g_oled_dirty = true;
            } else if (ev == ENC_EVENT_CCW) {
                g_scroll     = (g_scroll == 0u) ? max_scroll : (uint8_t)(g_scroll - 1u);
                g_oled_dirty = true;
            }
        }
        if (ev == ENC_EVENT_PRESS_SHORT || ev == ENC_EVENT_PRESS_LONG) {
            menu_go_back(false);
        }
        return;
    }

    if (g_state == MENU_STATE_VOLUME && g_vol_edit_mode) {
        if (ev == ENC_EVENT_CW) {
            g_vol_dim_active = false;
            audio_engine_adjust_volume(1);
            g_oled_dirty = true;
        } else if (ev == ENC_EVENT_CCW) {
            g_vol_dim_active = false;
            audio_engine_adjust_volume(-1);
            g_oled_dirty = true;
        } else if (ev == ENC_EVENT_PRESS_SHORT || ev == ENC_EVENT_PRESS_LONG) {
            g_vol_edit_mode = false;
            g_oled_dirty    = true;
        }
        return;
    }

    if (g_state == MENU_STATE_SIGGEN && g_siggen_edit_mode != 0u) {
        if (ev == ENC_EVENT_CW || ev == ENC_EVENT_CCW) {
            siggen_config_t sg;
            audio_engine_get_siggen_config(&sg);
            const bool cw = (ev == ENC_EVENT_CW);
            if (g_siggen_edit_mode == 1u) {
                const float f    = sg.freq_hz;
                const float step = (f < 100.0f)   ? 10.0f  :
                                   (f < 1000.0f)  ? 50.0f  :
                                   (f < 10000.0f) ? 250.0f : 500.0f;
                audio_engine_set_siggen_freq(f + (cw ? step : -step));
            } else {
                audio_engine_set_siggen_level_db(sg.level_dbfs + (cw ? 1.0f : -1.0f));
            }
            g_oled_dirty = true;
        } else if (ev == ENC_EVENT_PRESS_SHORT || ev == ENC_EVENT_PRESS_LONG) {
            g_siggen_edit_mode = 0u;
            g_oled_dirty       = true;
        }
        return;
    }

    const uint8_t count = menu_item_count(g_state);
    if (ev == ENC_EVENT_CW && count > 0u) {
        g_cursor     = (uint8_t)((g_cursor + 1u) % count);
        g_oled_dirty = true;
    } else if (ev == ENC_EVENT_CCW && count > 0u) {
        g_cursor     = (g_cursor == 0u) ? (uint8_t)(count - 1u) : (uint8_t)(g_cursor - 1u);
        g_oled_dirty = true;
    } else if (ev == ENC_EVENT_PRESS_SHORT) {
        menu_activate_item(g_cursor, false);
    } else if (ev == ENC_EVENT_PRESS_LONG) {
        menu_go_back(false);
    }
}

/* ============================================================================
 * USART Command Handling (Synchronized with Encoder State Machine)
 * ============================================================================ */
static void handle_uart_cmd(const uart_cmd_t *cmd) {
    switch (cmd->id) {
        case UART_CMD_HELP:
            uart_parser_print_help();
            break;
        case UART_CMD_MENU:
            menu_transition(MENU_STATE_MAIN, true);
            break;
        case UART_CMD_BACK:
            menu_go_back(true);
            break;
        case UART_CMD_EXIT:
            menu_transition(MENU_STATE_IDLE, true);
            break;
        case UART_CMD_STATUS:
            print_uart_status();
            break;
        case UART_CMD_PERF:
            perf_diag_print_uart();
            break;
        case UART_CMD_PERF_RESET:
            perf_diag_reset();
            printf("OK: RT-01 performance stats reset.\n");
            break;
        case UART_CMD_PINOUT:
            print_uart_pinout();
            break;
        case UART_CMD_LOG:
            event_log_clear_alert();
            event_log_print_uart();
            g_oled_dirty = true;
            break;
        case UART_CMD_SAVE_CFG:
            do_save_config();
            break;
        case UART_CMD_FACTORY_RESET:
            do_factory_reset();
            break;
        case UART_CMD_MENU_DIGIT:
            if (g_state == MENU_STATE_IDLE) {
                printf("Note: Enter 'menu' first or use a direct command ('help').\n");
            } else if (cmd->arg.digit == 0u) {
                menu_go_back(true);
            } else {
                const uint8_t idx = (uint8_t)(cmd->arg.digit - 1u);
                if (idx < (uint8_t)(menu_item_count(g_state) - 1u)) {
                    menu_activate_item(idx, true);
                }
            }
            break;
        case UART_CMD_SET_INPUT:
            audio_engine_set_input(cmd->arg.input_src);
            printf("OK: Input = %s\n", input_name(cmd->arg.input_src));
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_FILTER:
            audio_engine_set_filter(cmd->arg.filter_mode);
            printf("OK: Filter = %s\n", filter_short(cmd->arg.filter_mode));
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_OSR:
            apply_osr_with_feedback(cmd->arg.osr);
            break;
        case UART_CMD_SET_DAC:
            apply_dac_with_feedback(cmd->arg.dac_mode);
            break;
        case UART_CMD_SET_BITS:
            apply_bits_with_feedback(cmd->arg.bits);
            break;
        case UART_CMD_SET_DITHER:
            apply_dither_with_feedback(cmd->arg.flag);
            break;
        case UART_CMD_SET_SHAPER:
            apply_shaper_with_feedback(cmd->arg.shaper);
            break;
        case UART_CMD_SET_SLEW:
            apply_slew_with_feedback(cmd->arg.flag);
            break;
        case UART_CMD_SET_DEM:
            apply_dem_with_feedback(cmd->arg.dem_mode);
            break;
        case UART_CMD_SET_DEM_SPREAD:
            apply_dem_spread_with_feedback(cmd->arg.dem_spread);
            break;
        case UART_CMD_SET_FS: {
            audio_engine_set_sample_rate(cmd->arg.fs_hz);
            dspmax_runtime_config_t after;
            audio_engine_get_config(&after);
            printf("OK: Sample Rate = %lu Hz (OSR = %ux, TCXO = %s)\n",
                   (unsigned long)after.sample_rate_hz,
                   (unsigned)after.osr_factor,
                   (tcxo_family_for_fs(after.sample_rate_hz) == DSPMAX_CLK_FAMILY_44K)
                       ? "22.5792 MHz" : "24.5760 MHz");
            g_oled_dirty = true;
            break;
        }
        case UART_CMD_SET_AUTO_FS:
            audio_engine_set_auto_fs(cmd->arg.flag);
            printf("OK: Auto-Fs = %s\n", cmd->arg.flag ? "ON" : "OFF");
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_CLK_MODE:
            audio_engine_set_clk_mode(cmd->arg.clk_mode);
            printf("OK: Clock Mode = %s\n",
                   (cmd->arg.clk_mode == DSPMAX_CLK_SYNC_SLAVE)
                       ? "SYNC (Integer Divider)" : "ASYNC (Soft-VCXO)");
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_CLK_SOURCE:
            audio_engine_set_clk_source(cmd->arg.clk_source);
            printf("OK: Clock Source = %s\n", clk_src_short(cmd->arg.clk_source));
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_VCXO_BW:
            audio_engine_set_vcxo_bw(cmd->arg.vcxo_bw);
            printf("OK: VCXO Bandwidth = %s\n", vcxo_bw_short(cmd->arg.vcxo_bw));
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_MCLK_OUT:
            audio_engine_set_mclk_out(cmd->arg.flag);
            printf("OK: MCLK Output GP13 = %s\n", cmd->arg.flag ? "ON" : "OFF");
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_FIFO_TARGET:
            if (audio_engine_set_fifo_target(cmd->arg.fifo_frames)) {
                audio_engine_status_t st;
                audio_engine_get_status(&st);
                printf("OK: RX-FIFO = %u frames (latency ~%.2f ms)\n",
                       (unsigned)cmd->arg.fifo_frames, (double)st.latency_ms);
            }
            g_oled_dirty = true;
            break;
        case UART_CMD_TCXO_RESCAN: {
            const bool ok = audio_engine_rescan_tcxo();
            audio_engine_status_t st;
            audio_engine_get_status(&st);
            printf("TCXO Re-Scan: %s (%lu kHz)\n",
                   ok ? "EXT TCXO OK" : "Int-PLL active",
                   (unsigned long)st.measured_tcxo_khz);
            g_oled_dirty = true;
            break;
        }
        case UART_CMD_SET_VOL_STEP:
            g_vol_dim_active = false;
            audio_engine_set_volume_step(cmd->arg.vol_step);
            printf("OK: Volume = %u%% (%.1f dB)\n",
                   (unsigned)audio_engine_get_volume_step(),
                   (double)audio_engine_get_volume_db());
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_VOL_DB:
            g_vol_dim_active = false;
            audio_engine_set_volume_db(cmd->arg.fval);
            printf("OK: Volume = %u%% (%.1f dB)\n",
                   (unsigned)audio_engine_get_volume_step(),
                   (double)audio_engine_get_volume_db());
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_VOL_CURVE:
            audio_engine_set_vol_curve(cmd->arg.vol_curve);
            printf("OK: Volume Curve = %s (%.1f dB @ %u%%)\n",
                   vol_curve_short(cmd->arg.vol_curve),
                   (double)audio_engine_get_volume_db(),
                   (unsigned)audio_engine_get_volume_step());
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_VOL_POT:
            audio_engine_set_vol_pot_enabled(cmd->arg.flag);
            if (g_vol_pot) {
                volume_pot_set_enabled(g_vol_pot, cmd->arg.flag);
            }
            printf("OK: Volume Source = %s\n", cmd->arg.flag ? "Pot+Encoder" : "Encoder Only");
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_VOL_FILTER:
            audio_engine_set_vol_pot_filter(cmd->arg.pot_filter);
            if (g_vol_pot) {
                volume_pot_set_filter_mode(g_vol_pot, (uint8_t)cmd->arg.pot_filter);
            }
            printf("OK: Pot Filter = %s\n", pot_flt_short(cmd->arg.pot_filter));
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_VOL_RAMP:
            if (audio_engine_set_vol_ramp_ms(cmd->arg.vol_ramp_ms)) {
                printf("OK: Volume Ramp = %u ms\n", (unsigned)cmd->arg.vol_ramp_ms);
            }
            g_oled_dirty = true;
            break;
        case UART_CMD_POT_CAL:
            if (!g_vol_pot) {
                printf("No ADC pot initialized.\n");
                break;
            }
            if (cmd->arg.pot_op == 1u) {
                printf("%s (min=%.0f)\n",
                       volume_pot_cal_min(g_vol_pot) ? "OK: Pot MIN calibrated" : "Error: MIN too close to MAX",
                       (double)g_vol_pot->cal_min_raw);
            } else if (cmd->arg.pot_op == 2u) {
                printf("%s (max=%.0f)\n",
                       volume_pot_cal_max(g_vol_pot) ? "OK: Pot MAX calibrated" : "Error: MAX too close to MIN",
                       (double)g_vol_pot->cal_max_raw);
            } else if (cmd->arg.pot_op == 3u) {
                printf("%s (gamma=%.3f)\n",
                       volume_pot_cal_mid(g_vol_pot) ? "OK: Pot MID calibrated" : "Error: set pot near 50%%",
                       (double)g_vol_pot->curve_gamma);
            } else if (cmd->arg.pot_op == 4u) {
                volume_pot_cal_reset(g_vol_pot);
                printf("OK: Pot calibration reset to default.\n");
            }
            printf("  Pot ADC2: raw=%.0f | min=%.0f | max=%.0f | gamma=%.3f | step=%u%%\n",
                   (double)g_vol_pot->ema_raw,
                   (double)g_vol_pot->cal_min_raw,
                   (double)g_vol_pot->cal_max_raw,
                   (double)g_vol_pot->curve_gamma,
                   (unsigned)g_vol_pot->current_step);
            if (g_vol_pot->enabled) {
                audio_engine_set_volume_step(volume_pot_get_step(g_vol_pot));
            }
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_MUTE:
            audio_engine_set_mute(cmd->arg.flag);
            printf("OK: Soft-Mute = %s\n", cmd->arg.flag ? "ON" : "OFF");
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_DIAG:
            g_diag_enabled = cmd->arg.flag;
            printf("OK: Diagnostics log = %s\n", g_diag_enabled ? "ON" : "OFF");
            break;
        case UART_CMD_GEN_WAVE:
            if (cmd->arg.gen_wave != SIGGEN_WAVE_OFF) {
                g_siggen_last_wave = cmd->arg.gen_wave;
            }
            audio_engine_set_siggen_wave(cmd->arg.gen_wave);
            printf("OK: SigGen = %s\n", siggen_wave_short(cmd->arg.gen_wave));
            g_oled_dirty = true;
            break;
        case UART_CMD_GEN_FREQ:
            audio_engine_set_siggen_freq(cmd->arg.fval);
            printf("OK: SigGen Freq = %.1f Hz\n", (double)cmd->arg.fval);
            g_oled_dirty = true;
            break;
        case UART_CMD_GEN_LEVEL:
            audio_engine_set_siggen_level_db(cmd->arg.fval);
            printf("OK: SigGen Level = %.1f dBFS\n", (double)cmd->arg.fval);
            g_oled_dirty = true;
            break;
        case UART_CMD_GEN_CH:
            audio_engine_set_siggen_channel(cmd->arg.gen_ch);
            printf("OK: SigGen Ch = %s\n", siggen_ch_short(cmd->arg.gen_ch));
            g_oled_dirty = true;
            break;
        case UART_CMD_UNKNOWN:
            printf("Unknown command: '%s' ('help' for overview)\n", cmd->raw_line);
            break;
        default:
            break;
    }
}

/* ============================================================================
 * Public API
 * ============================================================================ */
void ui_menu_init(oled_t *oled, rotary_encoder_t *enc,
                  volume_pot_t *vol_pot, uart_parser_t *uart) {
    g_oled               = oled;
    g_enc                = enc;
    g_vol_pot            = vol_pot;
    g_uart               = uart;
    g_state              = MENU_STATE_IDLE;
    g_cursor             = 0u;
    g_scroll             = 0u;
    g_home_page          = 0u;
    g_vol_edit_mode      = false;
    g_siggen_edit_mode   = 0u;
    g_oled_dirty         = true;
    g_next_oled_refresh  = make_timeout_time_ms(250);
    g_next_uart_diag     = make_timeout_time_ms(2000);
    g_ui_initialized     = true;
    oled_render_now();
}

void ui_menu_poll(void) {
    if (!g_ui_initialized) {
        return;
    }

    /* 0. Non-time-critical control task: Auto-Fs detection & TCXO family switch */
    if (audio_engine_poll_control()) {
        dspmax_runtime_config_t cfg;
        audio_engine_status_t   st;
        audio_engine_get_config(&cfg);
        audio_engine_get_status(&st);
        printf("[Auto-Fs] %lu Hz | OSR=%ux | TCXO=%s (%s) | Latency=%.2f ms\n",
               (unsigned long)cfg.sample_rate_hz,
               (unsigned)cfg.osr_factor,
               (st.clk_family == DSPMAX_CLK_FAMILY_44K) ? "22.5792M" : "24.5760M",
               st.ext_tcxo_detected ? "EXT" : "PLL",
               (double)st.latency_ms);
        g_oled_dirty = true;
    }

    /* 1a. Poll menu rotary encoder + pushbutton */
    if (g_enc) {
        rotary_event_t ev = rotary_encoder_poll(g_enc);
        if (ev != ENC_EVENT_NONE) {
            handle_encoder_event(ev);
        }
    }

    /* 1b. Poll 10k linear potentiometer (ADC2) when enabled */
    if (g_vol_pot) {
        uint8_t step = 0u;
        if (volume_pot_poll(g_vol_pot, &step)) {
            g_vol_dim_active = false;
            audio_engine_set_volume_step(step);
            g_oled_dirty = true;
        }
    }

    /* 2. USART-Parser abfragen */
    if (g_uart) {
        uart_cmd_t cmd;
        if (uart_parser_poll(g_uart, &cmd)) {
            handle_uart_cmd(&cmd);
        }
    }

    /* 3. OLED bei Aenderung sofort oder alle 250 ms im Status-Screen aktualisieren */
    if (g_oled && g_oled->present) {
        if (g_oled_dirty || ((OLED_WIDTH == 256 || g_state == MENU_STATE_IDLE) && time_reached(g_next_oled_refresh))) {
            g_next_oled_refresh = make_timeout_time_ms(250);
            oled_render_now();
        }
    }

    /* 4. Optionales periodisches UART-Diagnose-Log */
    if (g_diag_enabled && time_reached(g_next_uart_diag)) {
        g_next_uart_diag = make_timeout_time_ms(2000);
        audio_engine_status_t st;
        audio_engine_get_status(&st);
        printf("[DSPMax] %s | DMA_RX=%lu/%u | VCXO=%.2f ppm | UR=%lu OR=%lu\n",
               st.rx_locked ? "LOCKED" : "WAIT",
               (unsigned long)st.dma_rx_level,
               (unsigned)st.dma_rx_capacity,
               (double)st.vcxo_trim_ppm,
               (unsigned long)st.dma_rx_underruns,
               (unsigned long)st.dma_rx_overruns);
    }
}
