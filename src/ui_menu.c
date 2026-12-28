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
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "pico/time.h"
#include "hardware/adc.h"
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
static uint8_t           g_credits_page = 0u;
static bool              g_vol_edit_mode    = false;
static bool              g_vol_dim_active   = false;
static uint8_t           g_vol_dim_prev_step = DSPMAX_VOL_DEFAULT_STEP;
static uint8_t           g_siggen_edit_mode  = 0u; /* 0 = nav, 1 = freq, 2 = level */
static siggen_wave_t     g_siggen_last_wave  = SIGGEN_WAVE_SINE;
static bool              g_oled_dirty   = true;
static bool              g_diag_enabled = false;
static absolute_time_t   g_next_oled_refresh;
static absolute_time_t   g_next_uart_diag;

/* Display-Steuerung: Auto-Dim & 2D-Pixel-Shift-Orbiting (Burn-In-Schutz) */
static bool              g_oled_dimmed         = false;
static uint8_t           g_oled_eff_brightness = 80u;
static uint32_t          g_last_activity_ms    = 0u;
static uint32_t          g_next_orbit_ms       = 0u;
static uint8_t           g_orbit_step          = 0u;

static const int8_t k_orbit_dx[14] = { 0,  1,  2,  2,  1,  0, -1, -2, -2, -2, -1,  0,  1,  2 };
static const int8_t k_orbit_dy[14] = { 0,  0,  0,  1,  1,  1,  1,  1,  0, -1, -1, -1, -1, -1 };

static uint8_t ui_compute_eff_brightness(uint8_t abs_bri, bool dimmed) {
    if (abs_bri < 10u)  abs_bri = 10u;
    if (abs_bri > 100u) abs_bri = 100u;
    if (!dimmed) return abs_bri;
    uint8_t d = (uint8_t)(abs_bri / 4u);
    return (d < 10u) ? 10u : d;
}

static void ui_display_apply_brightness(void) {
    dspmax_runtime_config_t cfg;
    audio_engine_get_config(&cfg);
    const uint8_t eff = ui_compute_eff_brightness(cfg.oled_brightness, g_oled_dimmed);
    if (eff != g_oled_eff_brightness) {
        g_oled_eff_brightness = eff;
        g_oled_dirty = true;
    }
    if (g_oled && g_oled->present) {
        oled_set_brightness(g_oled, eff);
    }
}

static void ui_display_wake(void) {
    g_last_activity_ms = to_ms_since_boot(get_absolute_time());
    if (g_oled_dimmed) {
        g_oled_dimmed = false;
        ui_display_apply_brightness();
    }
}

static void ui_display_poll_power_and_burnin(void) {
    if (!g_oled || !g_oled->present) {
        return;
    }
    dspmax_runtime_config_t cfg;
    audio_engine_get_config(&cfg);
    const uint32_t now_ms = to_ms_since_boot(get_absolute_time());

    /* 1. Zeitbasierte Absenkung der absoluten Helligkeit (Auto-Dim) */
    if (cfg.oled_dim_timeout_s > 0u) {
        const uint32_t timeout_ms = (uint32_t)cfg.oled_dim_timeout_s * 1000u;
        if (!g_oled_dimmed && (now_ms - g_last_activity_ms) >= timeout_ms) {
            g_oled_dimmed = true;
            ui_display_apply_brightness();
        }
    } else if (g_oled_dimmed) {
        g_oled_dimmed = false;
        ui_display_apply_brightness();
    }

    /* 2. Burn-In-Schutz: langsamer 2D-Pixel-Shift-Orbit (+/-2 px X, +/-1 px Y, alle 45 s) */
    if (cfg.oled_burnin_prot) {
        if ((int32_t)(now_ms - g_next_orbit_ms) >= 0) {
            g_next_orbit_ms = now_ms + 45000u;
            g_orbit_step = (uint8_t)((g_orbit_step + 1u) % 14u);
            oled_set_pixel_shift(g_oled, k_orbit_dx[g_orbit_step], k_orbit_dy[g_orbit_step]);
            g_oled_dirty = true;
        }
    } else if (g_oled->shift_x != 0 || g_oled->shift_y != 0) {
        oled_set_pixel_shift(g_oled, 0, 0);
        g_orbit_step = 0u;
        g_oled_dirty = true;
    }
}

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

static void format_filter_name(dspmax_filter_mode_t f, dspmax_dac_mode_t d,
                               char *buf, size_t len) {
    if (f == DSPMAX_FILTER_LEGACY) {
        snprintf(buf, len, "Legacy %s", filter_legacy_chip_name(d));
    } else {
        snprintf(buf, len, "%s", filter_short(f));
    }
}

static bool dac_is_4pin_bal(dspmax_dac_mode_t d) {
    return (d == DSPMAX_DAC_BURRBROWN_24_BAL || d == DSPMAX_DAC_BURRBROWN_20_BAL ||
            d == DSPMAX_DAC_BURRBROWN_18_BAL || d == DSPMAX_DAC_BURRBROWN_16_BAL ||
            d == DSPMAX_DAC_TDA1541_SIM_BAL  || d == DSPMAX_DAC_TDA1540_BAL);
}

static const char *dac_short(dspmax_dac_mode_t d) {
    switch (d) {
        case DSPMAX_DAC_I2S_16:          return "I2S 16b (32f)";
        case DSPMAX_DAC_I2S_16_BAL:      return "I2S 16b BAL";
        case DSPMAX_DAC_I2S_32:          return "I2S 32b (64f)";
        case DSPMAX_DAC_I2S_32_BAL:      return "I2S 32b BAL";
        case DSPMAX_DAC_BURRBROWN_24:    return "BurrBrown 24b";
        case DSPMAX_DAC_BURRBROWN_24_BAL:return "BB 24b BAL";
        case DSPMAX_DAC_BURRBROWN_20:    return "BurrBrown 20b";
        case DSPMAX_DAC_BURRBROWN_20_BAL:return "BB 20b BAL";
        case DSPMAX_DAC_BURRBROWN_18:    return "BurrBrown 18b";
        case DSPMAX_DAC_BURRBROWN_18_BAL:return "BB 18b BAL";
        case DSPMAX_DAC_BURRBROWN_16:    return "BurrBrown 16b";
        case DSPMAX_DAC_BURRBROWN_16_BAL:return "BB 16b BAL";
        case DSPMAX_DAC_TDA1541_SIM:     return "TDA1541 SIM";
        case DSPMAX_DAC_TDA1541_SIM_BAL: return "TDA1541 BAL";
        case DSPMAX_DAC_TDA1541_STAG:    return "TDA1541 STAG";
        case DSPMAX_DAC_TDA1540:         return "TDA1540 SIM";
        case DSPMAX_DAC_TDA1540_BAL:     return "TDA1540 BAL";
        default:                         return "BurrBrown 24b";
    }
}

static const char *shaper_short(uint8_t order) {
    switch (order) {
        case DSPMAX_SHAPER_1ST: return "1st";
        case DSPMAX_SHAPER_2ND: return "2nd";
        case DSPMAX_SHAPER_3RD: return "3rd";
        case DSPMAX_SHAPER_4TH: return "4th";
        case DSPMAX_SHAPER_5TH: return "5th!";
        default:                return "OFF";
    }
}

static const char *deemph_short(dspmax_deemph_mode_t m) {
    if (m == DSPMAX_DEEMPH_ON)   return "ON";
    if (m == DSPMAX_DEEMPH_AUTO) return "Auto";
    return "OFF";
}

static const char *hdcd_short(dspmax_hdcd_mode_t m) {
    if (m == DSPMAX_HDCD_AUTO)   return "Auto (Lvl)";
    if (m == DSPMAX_HDCD_PMD100) return "PMD100 -6dB";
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
        case MENU_STATE_MAIN:          return "Menu";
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
        case MENU_STATE_DISPLAY:       return "Display";
        case MENU_STATE_PINOUT:        return "Pico2 Pinout";
        case MENU_STATE_EVENTS:        return "Event Log";
        case MENU_STATE_CREDITS:       return "Credits";
        default:                       return "Audio";
    }
}

static uint8_t menu_item_count(menu_state_t s) {
    switch (s) {
        case MENU_STATE_MAIN:          return 18u; /* 17 items + Close */
        case MENU_STATE_INPUT:         return 4u;  /* 3 sources + Back */
        case MENU_STATE_VOLUME:        return 8u;  /* 7 options + Back */
        case MENU_STATE_FILTER:        return FILTER_PROFILE_COUNT + 1u;
        case MENU_STATE_DAC:           return DSPMAX_DAC_MODE_COUNT + 1u; /* 17 DACs + Back */
        case MENU_STATE_AUDIO_OPTS:    return 15u; /* 5 bits + dither + shaper + hdcd + deemph + phase + bal + dc + xfeed + mute + Back */
        case MENU_STATE_SAMPLERATE:    return 8u;  /* 6 rates + Auto-Fs + Back */
        case MENU_STATE_OSR:           return 6u;  /* 16x, 8x, 4x, 2x, 1x NOS + Back */
        case MENU_STATE_SIGGEN:        return 7u;  /* State, Wave, Freq, Level, Ch, Presets + Back */
        case MENU_STATE_SIGGEN_PARAMS: return 14u; /* 13 Presets + Back */
        case MENU_STATE_DEM:           return 9u;  /* OFF, 1/8..3x, Spread-DEM + Back */
        case MENU_STATE_SLEW:          return 3u;  /* OFF, LIM + Back */
        case MENU_STATE_CLOCKING:      return 9u;  /* 7 options + status line + Back */
        case MENU_STATE_DISPLAY:       return 4u;  /* Brightness, Auto-Dim, Burn-In + Back */
        default:                       return 0u;
    }
}

static const uint32_t k_sample_rates[6] = {
    44100u, 48000u, 88200u, 96000u, 176400u, 192000u
};
static const uint8_t k_osr_factors[5] = { 16u, 8u, 4u, 2u, 1u };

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
            static const char *const k_main[17] = {
                " Input", " Volume", " Signal Generator", " Sample Rate",
                " Oversampling", " Digital Filter", " Audio Opts", " DAC Mode",
                " Clocking", " DEM Clock", " PIO Slew", " Display",
                " Pinout P01-40", " Events / Log", " Save Config", " Status",
                " Credits"
            };
            if (idx == 13u && event_log_has_alert()) {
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
            char fname[24];
            format_filter_name(filter_profiles[idx].id, cfg.dac_mode, fname, sizeof(fname));
            snprintf(buf, len, "%c%s", act ? '*' : ' ', fname);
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
                case 5u: snprintf(buf, len, "%cDither: %s",   cfg.dither_enabled ? '*' : ' ', cfg.dither_enabled ? "ON" : "OFF"); break;
                case 6u: snprintf(buf, len, "%cShaper: %s",   (cfg.shaper_order > 0u) ? '*' : ' ', shaper_short(cfg.shaper_order)); break;
                case 7u: snprintf(buf, len, "%cHDCD: %s",     (cfg.hdcd_mode != DSPMAX_HDCD_OFF) ? '*' : ' ', hdcd_short(cfg.hdcd_mode)); break;
                case 8u: snprintf(buf, len, "%cDe-Emph: %s",  st.deemph_active ? '*' : ' ', deemph_short(cfg.deemph_mode)); break;
                case 9u: snprintf(buf, len, "%cPhase: %s",    cfg.invert_phase ? '*' : ' ', cfg.invert_phase ? "180 INV" : "0 deg"); break;
                case 10u:
                    if (cfg.balance_half_db == 0) {
                        snprintf(buf, len, " Balance: Center");
                    } else if (cfg.balance_half_db > 0) {
                        unsigned d10 = (unsigned)cfg.balance_half_db * 5u;
                        snprintf(buf, len, "*Bal: R +%u.%udB", d10 / 10u, d10 % 10u);
                    } else {
                        unsigned d10 = (unsigned)(-cfg.balance_half_db) * 5u;
                        snprintf(buf, len, "*Bal: L +%u.%udB", d10 / 10u, d10 % 10u);
                    }
                    break;
                case 11u: snprintf(buf, len, "%cDC Block: %s", cfg.dc_blocker ? '*' : ' ', cfg.dc_blocker ? "ON (3Hz)" : "OFF"); break;
                case 12u: snprintf(buf, len, "%cCrossfeed: %s",cfg.crossfeed  ? '*' : ' ', cfg.crossfeed  ? "ON" : "OFF"); break;
                default:  snprintf(buf, len, "%cSoft-Mute: %s",st.muted       ? '*' : ' ', st.muted       ? "ON" : "OFF"); break;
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
            static const char *const k_lbl[5] = {
                "16x Oversamp.", "8x Oversamp.", "4x Oversamp.", "2x Oversamp.", "1x NOS"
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

        case MENU_STATE_DISPLAY:
            switch (idx) {
                case 0u:
                    snprintf(buf, len, " Brightness: %u%%", (unsigned)cfg.oled_brightness);
                    break;
                case 1u:
                    if (cfg.oled_dim_timeout_s == 0u) {
                        snprintf(buf, len, " Auto-Dim: OFF");
                    } else if (cfg.oled_dim_timeout_s >= 60u && (cfg.oled_dim_timeout_s % 60u) == 0u) {
                        snprintf(buf, len, " Auto-Dim: %um", (unsigned)(cfg.oled_dim_timeout_s / 60u));
                    } else {
                        snprintf(buf, len, " Auto-Dim: %us", (unsigned)cfg.oled_dim_timeout_s);
                    }
                    break;
                default:
                    snprintf(buf, len, " Burn-In: %s", cfg.oled_burnin_prot ? "Orbit" : "OFF");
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
    char flt_name[24];
    format_filter_name(cfg.filter_mode, cfg.dac_mode, flt_name, sizeof(flt_name));
    printf("  Filter    : %s | OSR: %ux (%lu Hz)\n",
           cfg.osr_factor == DSPMAX_OSR_1X ? "NOS (1x)" : flt_name,
           (unsigned)cfg.osr_factor,
           (unsigned long)out_fs);
    printf("  DAC Mode  : %s (%u-bit)\n", dac_short(cfg.dac_mode), (unsigned)cfg.output_bits);
    if (cfg.dac_mode == DSPMAX_DAC_I2S_16 || cfg.dac_mode == DSPMAX_DAC_I2S_16_BAL ||
        cfg.dac_mode == DSPMAX_DAC_I2S_32 || cfg.dac_mode == DSPMAX_DAC_I2S_32_BAL) {
        const uint32_t bck_mul = (cfg.dac_mode == DSPMAX_DAC_I2S_16 || cfg.dac_mode == DSPMAX_DAC_I2S_16_BAL) ? 32u : 64u;
        printf("  I2S Clock : %lu BCK/Frame -> BCK = %lu Hz\n",
               (unsigned long)bck_mul, (unsigned long)(out_fs * bck_mul));
    }
    printf("  Dither    : %s | Shaper: %s%s | HDCD: %s%s | Soft-Mute: %s\n",
           cfg.dither_enabled ? "ON" : "OFF",
           shaper_short(cfg.shaper_order),
           (cfg.osr_factor <= DSPMAX_OSR_1X && cfg.shaper_order > 0u) ? " [1x-NOS Bypass]" : "",
           hdcd_short(cfg.hdcd_mode),
           st.hdcd_active ? (st.hdcd_pe_active ? " [LOCK+PE]" : " [LOCK]") : "",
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
/* Helligkeits-skalierte Graustufen fuer hohen Kontrast zwischen abgedunkelten
 * Sekundaerelementen und aktiven Werten (15):
 *   - Bei hoher absoluter Helligkeit (80..100 %) tiefer abgedunkelt (4 vs. 15)
 *   - Bei niedriger Helligkeit / Auto-Dim leicht angehoben (6..7 vs. 15), damit lesbar */
static uint8_t wide_gray_label(void) {
    return (uint8_t)(7u - (g_oled_eff_brightness * 3u) / 100u); /* 10%->7 .. 100%->4 */
}

static uint8_t wide_gray_mid(void) {
    return (uint8_t)(wide_gray_label() + 2u); /* 10%->9 .. 100%->6 */
}

static uint8_t wide_gray_subtle(void) {
    return (uint8_t)(4u - (g_oled_eff_brightness * 2u) / 100u); /* 10%->4 .. 100%->2 */
}

/* Two columns of 20 cells. Keep the 5x7 strokes at native panel resolution. */
static void wide_meter(unsigned x, unsigned y, unsigned segments, unsigned pct) {
    const uint8_t bg = wide_gray_subtle();
    unsigned lit = (pct * segments + 50u) / 100u;
    for (unsigned i = 0; i < segments; ++i)
        for (unsigned dy = 0; dy < 5; ++dy)
            for (unsigned dx = 0; dx < 2; ++dx)
                oled_gray_pixel(g_oled, x + 3*i + dx, y + dy, i < lit ? 15u : bg);
}

static void wide_header(const char *title, const char *badge) {
    char volume[16];
    format_vol_header(volume, sizeof(volume));
    const uint8_t sub = wide_gray_subtle();
    oled_text(g_oled, 3, 2, title, 15, 0);
    oled_text(g_oled, 135, 2, badge, wide_gray_mid(), 0);
    if (event_log_has_alert()) oled_text(g_oled, 124, 2, "!", 15, 0);
    wide_meter(169, 3, 13, strstr(volume, "MUTE") ? 0 : audio_engine_get_volume_step());
    oled_text(g_oled, 212, 2, volume, 15, 0);
    for (unsigned x = 2; x < 254; ++x)
        oled_gray_pixel(g_oled, x, 11, x < 40 ? 12u : sub);
}

static void wide_field(unsigned column, unsigned row, const char *label, const char *value) {
    unsigned x = column ? 133 : 3;
    unsigned y = 15 + 10 * row;
    unsigned size = strlen(value);
    if (size > 20) size = 20;
    if (strlen(label) + size < 20)
        oled_text(g_oled, x, y, label, wide_gray_label(), 0);
    oled_text(g_oled, x + 6 * (20 - size), y, value, 15, 0);
}

static void wide_divider(unsigned x) {
    const uint8_t sub = wide_gray_subtle();
    for (unsigned y = 15; y < 62; ++y) oled_gray_pixel(g_oled, x, y, sub);
}

/* Echtzeit-Aussteuerungsanzeige (L/R, -60 .. 0 dBFS) links auf Seite 1/5 (IN) & 2/5 (OUT) */
#define VU_MIN_DB       (-60.0f)
#define VU_SEGMENTS     27u
#define VU_BAR_X        14u
#define VU_BAR_STEP     4u      /* 3 px Segment + 1 px Spalt -> 107 px Gesamtbreite (x=14..120) */
#define VU_HOLD_MS      700u

typedef struct {
    float    l_db;
    float    r_db;
    float    peak_l_db;
    float    peak_r_db;
    uint32_t hold_l_ms;
    uint32_t hold_r_ms;
    uint32_t last_ms;
} vu_state_t;

static vu_state_t g_vu_in  = { VU_MIN_DB, VU_MIN_DB, VU_MIN_DB, VU_MIN_DB, 0u, 0u, 0u };
static vu_state_t g_vu_out = { VU_MIN_DB, VU_MIN_DB, VU_MIN_DB, VU_MIN_DB, 0u, 0u, 0u };

static unsigned vu_db_to_seg(float db) {
    if (db <= VU_MIN_DB) return 0u;
    if (db >= 0.0f)      return VU_SEGMENTS;
    float norm = (db - VU_MIN_DB) / (-VU_MIN_DB);
    unsigned seg = (unsigned)(norm * (float)VU_SEGMENTS + 0.5f);
    return (seg > VU_SEGMENTS) ? VU_SEGMENTS : seg;
}

static void vu_update_ballistics(vu_state_t *vu, bool is_output) {
    float raw_l = VU_MIN_DB;
    float raw_r = VU_MIN_DB;
    if (is_output) {
        audio_engine_read_out_peaks_dbfs(&raw_l, &raw_r);
    } else {
        audio_engine_read_peaks_dbfs(&raw_l, &raw_r);
    }
    if (raw_l < VU_MIN_DB) raw_l = VU_MIN_DB;
    if (raw_r < VU_MIN_DB) raw_r = VU_MIN_DB;

    const uint32_t now_ms = to_ms_since_boot(get_absolute_time());
    uint32_t dt_ms = (vu->last_ms != 0u && now_ms >= vu->last_ms)
                         ? (now_ms - vu->last_ms) : 33u;
    if (dt_ms > 250u) dt_ms = 250u;
    vu->last_ms = now_ms;
    const float bar_decay  = 0.028f * (float)dt_ms; /* ~28 dB/s sanfter Abfall */
    const float peak_decay = 0.015f * (float)dt_ms; /* ~15 dB/s nach Hold */

    /* Linker Kanal */
    if (raw_l >= vu->l_db) {
        vu->l_db = raw_l;
    } else {
        vu->l_db -= bar_decay;
        if (vu->l_db < raw_l) vu->l_db = raw_l;
    }
    if (raw_l >= vu->peak_l_db) {
        vu->peak_l_db = raw_l;
        vu->hold_l_ms = now_ms + VU_HOLD_MS;
    } else if ((int32_t)(now_ms - vu->hold_l_ms) >= 0) {
        vu->peak_l_db -= peak_decay;
        if (vu->peak_l_db < vu->l_db) vu->peak_l_db = vu->l_db;
    }

    /* Rechter Kanal */
    if (raw_r >= vu->r_db) {
        vu->r_db = raw_r;
    } else {
        vu->r_db -= bar_decay;
        if (vu->r_db < raw_r) vu->r_db = raw_r;
    }
    if (raw_r >= vu->peak_r_db) {
        vu->peak_r_db = raw_r;
        vu->hold_r_ms = now_ms + VU_HOLD_MS;
    } else if ((int32_t)(now_ms - vu->hold_r_ms) >= 0) {
        vu->peak_r_db -= peak_decay;
        if (vu->peak_r_db < vu->r_db) vu->peak_r_db = vu->r_db;
    }
}

static void wide_vu_bar(unsigned y, const char *ch_lbl, float level_db, float peak_db) {
    const uint8_t bg_shade  = wide_gray_subtle();
    const uint8_t low_shade = (uint8_t)(wide_gray_mid() + 2u);
    oled_text(g_oled, 3, (uint8_t)(y + 1u), ch_lbl, 13, 0);
    const unsigned lit  = vu_db_to_seg(level_db);
    const unsigned peak = vu_db_to_seg(peak_db);

    for (unsigned i = 0u; i < VU_SEGMENTS; ++i) {
        uint8_t shade = bg_shade; /* dezentes Grundraster */
        if (i < lit) {
            /* 4-Bit-Graustufenverlauf: -60..-12 dB (low_shade), -12..-3 dB (13), -3..0 dB (15) */
            shade = (i >= 25u) ? 15u : ((i >= 21u) ? 13u : low_shade);
        }
        if (peak > 0u && i == (peak - 1u)) {
            shade = 15u; /* Peak-Hold-Segment */
        }
        const unsigned sx = VU_BAR_X + i * VU_BAR_STEP;
        for (unsigned dy = 0u; dy < 7u; ++dy) {
            for (unsigned dx = 0u; dx < 3u; ++dx) {
                oled_gray_pixel(g_oled, (uint16_t)(sx + dx), (uint8_t)(y + dy), shade);
            }
        }
    }
}

static void wide_vu_panel(bool is_output) {
    vu_state_t *vu = is_output ? &g_vu_out : &g_vu_in;
    vu_update_ballistics(vu, is_output);

    const uint8_t lbl = wide_gray_label();
    const uint8_t mid = wide_gray_mid();
    const bool clip = (vu->peak_l_db >= -0.1f) || (vu->peak_r_db >= -0.1f);
    oled_text(g_oled, 3, 15, is_output ? "DAC OUT" : "INPUT", lbl, 0);
    oled_text(g_oled, clip ? 98 : 86, 15, clip ? "CLIP" : "0 dBFS", clip ? 15u : mid, 0);

    /* Feine dB-Skalen-Ticks ueber den Balken: -48, -24, -12, -6, -3, 0 dBFS */
    static const float k_ticks[] = { -48.0f, -24.0f, -12.0f, -6.0f, -3.0f, 0.0f };
    for (unsigned t = 0u; t < (sizeof(k_ticks) / sizeof(k_ticks[0])); ++t) {
        unsigned seg = vu_db_to_seg(k_ticks[t]);
        unsigned tx  = (seg > 0u) ? (VU_BAR_X + (seg - 1u) * VU_BAR_STEP + 1u) : VU_BAR_X;
        uint8_t  sh  = (t == 5u) ? 14u : lbl;
        oled_gray_pixel(g_oled, (uint16_t)tx, 25, sh);
        oled_gray_pixel(g_oled, (uint16_t)tx, 26, sh);
    }

    wide_vu_bar(29, "L", vu->l_db, vu->peak_l_db);
    wide_vu_bar(40, "R", vu->r_db, vu->peak_r_db);

    /* Kompakte Skalenbeschriftung unter den Balken */
    oled_text(g_oled, 24,  54, "-48", lbl, 0);
    oled_text(g_oled, 66,  54, "-24", lbl, 0);
    oled_text(g_oled, 91,  54, "-12", mid, 0);
    oled_text(g_oled, 114, 54, "0", 14, 0);
}

/* 3x5-Pixel-Mikroschrift fuer ultrakompakte Skalen- & Kanalbeschriftung (4 px Pitch) */
static void wide_micro_char(unsigned x, unsigned y, char c, uint8_t fg) {
    static const uint8_t k_digits[10][5] = {
        { 7, 5, 5, 5, 7 }, /* 0 */
        { 2, 6, 2, 2, 7 }, /* 1 */
        { 7, 1, 7, 4, 7 }, /* 2 */
        { 7, 1, 3, 1, 7 }, /* 3 */
        { 5, 5, 7, 1, 1 }, /* 4 */
        { 7, 4, 7, 1, 7 }, /* 5 */
        { 7, 4, 7, 5, 7 }, /* 6 */
        { 7, 1, 1, 2, 2 }, /* 7 */
        { 7, 5, 7, 5, 7 }, /* 8 */
        { 7, 5, 7, 1, 7 }  /* 9 */
    };
    static const uint8_t k_k[5] = { 4, 5, 6, 5, 5 };
    static const uint8_t k_L[5] = { 4, 4, 4, 4, 7 };
    static const uint8_t k_R[5] = { 6, 5, 6, 5, 5 };
    const uint8_t *rows = NULL;
    if (c >= '0' && c <= '9') {
        rows = k_digits[c - '0'];
    } else if (c == 'k' || c == 'K') {
        rows = k_k;
    } else if (c == 'L') {
        rows = k_L;
    } else if (c == 'R') {
        rows = k_R;
    } else {
        return;
    }
    for (unsigned ry = 0u; ry < 5u; ++ry) {
        const uint8_t bits = rows[ry];
        for (unsigned rx = 0u; rx < 3u; ++rx) {
            if (bits & (4u >> rx)) {
                oled_gray_pixel(g_oled, (uint16_t)(x + rx), (uint8_t)(y + ry), fg);
            }
        }
    }
}

static void wide_micro_text(unsigned x, unsigned y, const char *s, uint8_t fg) {
    for (; *s; ++s, x += 4u) {
        wide_micro_char(x, y, *s, fg);
    }
}

/* 256-Punkt-Stereo-FFT Spektrumanalyzer (Dual-Real Single-Pass FFT, 0 % IRQ-Last) */
#define UI_FFT_N        256u
#define UI_SPEC_BARS    28u

typedef struct {
    float    val_l[UI_SPEC_BARS];
    float    pk_l[UI_SPEC_BARS];
    uint32_t hold_l_ms[UI_SPEC_BARS];
    float    val_r[UI_SPEC_BARS];
    float    pk_r[UI_SPEC_BARS];
    uint32_t hold_r_ms[UI_SPEC_BARS];
    uint32_t last_ms;
} spec_state_t;

static spec_state_t g_spec_in;
static spec_state_t g_spec_out;
static float        g_fft_hann[UI_FFT_N];
static bool         g_fft_init_done = false;

static void ui_fft_radix2(float *re, float *im) {
    for (unsigned i = 1u, j = 0u; i < UI_FFT_N; ++i) {
        unsigned bit = UI_FFT_N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float tr = re[i]; re[i] = re[j]; re[j] = tr;
            float ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
    }
    for (unsigned len = 2u; len <= UI_FFT_N; len <<= 1) {
        const float ang    = -6.2831853f / (float)len;
        const float wlen_r = cosf(ang);
        const float wlen_i = sinf(ang);
        const unsigned half = len >> 1;
        for (unsigned i = 0u; i < UI_FFT_N; i += len) {
            float wr = 1.0f, wi = 0.0f;
            for (unsigned j = 0u; j < half; ++j) {
                const unsigned u = i + j;
                const unsigned v = u + half;
                const float vr = re[v] * wr - im[v] * wi;
                const float vi = re[v] * wi + im[v] * wr;
                re[v] = re[u] - vr;
                im[v] = im[u] - vi;
                re[u] += vr;
                im[u] += vi;
                const float nwr = wr * wlen_r - wi * wlen_i;
                wi = wr * wlen_i + wi * wlen_r;
                wr = nwr;
            }
        }
    }
}

static void wide_spectrum_draw_ch(unsigned base_y, unsigned max_h,
                                  float *val, float *pk, uint32_t *hold_ms,
                                  const float *band_norm,
                                  uint32_t now_ms, float decay, float pk_decay) {
    const uint8_t sub = wide_gray_subtle();
    const uint8_t mid = wide_gray_mid();
    for (unsigned b = 0u; b < UI_SPEC_BARS; ++b) {
        const float norm = band_norm[b];
        if (norm >= val[b]) {
            val[b] = norm;
        } else {
            val[b] -= decay;
            if (val[b] < norm) val[b] = norm;
        }
        if (norm >= pk[b]) {
            pk[b]      = norm;
            hold_ms[b] = now_ms + 600u;
        } else if ((int32_t)(now_ms - hold_ms[b]) >= 0) {
            pk[b] -= pk_decay;
            if (pk[b] < val[b]) pk[b] = val[b];
        }

        const unsigned h  = (unsigned)(val[b] * (float)max_h + 0.5f);
        unsigned       ph = (unsigned)(pk[b]  * (float)max_h + 0.5f);
        if (ph >= max_h) ph = max_h - 1u;
        const unsigned bx = 137u + b * 4u;
        for (unsigned dy = 0u; dy < max_h; ++dy) {
            const uint8_t py = (uint8_t)(base_y - dy);
            uint8_t sh = (dy == 0u) ? sub : 0u;
            if (dy < h) {
                sh = (dy >= 16u) ? 15u : ((dy >= 10u) ? 12u : (uint8_t)(mid + 2u));
            }
            if (ph > 0u && dy == ph) {
                sh = 15u;
            }
            if (sh > 0u) {
                oled_gray_pixel(g_oled, (uint16_t)bx,        py, sh);
                oled_gray_pixel(g_oled, (uint16_t)(bx + 1u), py, sh);
                oled_gray_pixel(g_oled, (uint16_t)(bx + 2u), py, sh);
            }
        }
    }
}

static void format_freq_micro(uint32_t hz, char *buf, size_t len) {
    if (hz < 1000u) {
        uint32_t r = ((hz + 50u) / 100u) * 100u;
        if (r < 100u) r = 100u;
        snprintf(buf, len, "%lu", (unsigned long)r);
    } else {
        uint32_t k = (hz + 500u) / 1000u;
        snprintf(buf, len, "%luk", (unsigned long)k);
    }
}

static void wide_spectrum_panel(bool is_output, uint32_t fs_hz) {
    if (!g_fft_init_done) {
        for (unsigned i = 0u; i < UI_FFT_N; ++i) {
            g_fft_hann[i] = 0.5f * (1.0f - cosf(6.2831853f * (float)i / (float)(UI_FFT_N - 1u)));
        }
        g_fft_init_done = true;
    }

    /* Static (.bss): Core-0-Stack ist nur 2 KiB gross (MSPLIM-Hardware-Guard)! */
    static int16_t raw_l[UI_FFT_N];
    static int16_t raw_r[UI_FFT_N];
    static float   re[UI_FFT_N];
    static float   im[UI_FFT_N];
    if (is_output) {
        audio_engine_read_out_fft_stereo(raw_l, raw_r);
    } else {
        audio_engine_read_fft_stereo(raw_l, raw_r);
    }
    /* Dual-Real-FFT: L im Realteil, R im Imaginaerteil -> beide Kanaele in 1 FFT! */
    for (unsigned i = 0u; i < UI_FFT_N; ++i) {
        re[i] = ((float)raw_l[i] / 32768.0f) * g_fft_hann[i];
        im[i] = ((float)raw_r[i] / 32768.0f) * g_fft_hann[i];
    }
    ui_fft_radix2(re, im);

    static const uint8_t k_bin_edges[UI_SPEC_BARS + 1u] = {
        1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 14, 16, 19, 22, 26,
        30, 35, 41, 48, 56, 65, 75, 85, 95, 105, 116, 122, 128
    };
    float norm_l[UI_SPEC_BARS];
    float norm_r[UI_SPEC_BARS];
    for (unsigned b = 0u; b < UI_SPEC_BARS; ++b) {
        float pmax_l = 0.0f;
        float pmax_r = 0.0f;
        for (unsigned k = k_bin_edges[b]; k < k_bin_edges[b + 1u]; ++k) {
            const unsigned nk = UI_FFT_N - k; /* 129..255 fuer k = 1..127 */
            const float xl_r  = 0.5f * (re[k] + re[nk]);
            const float xl_i  = 0.5f * (im[k] - im[nk]);
            const float xr_r  = 0.5f * (im[k] + im[nk]);
            const float xr_i  = 0.5f * (re[nk] - re[k]);
            const float ml2   = xl_r * xl_r + xl_i * xl_i;
            const float mr2   = xr_r * xr_r + xr_i * xr_i;
            if (ml2 > pmax_l) pmax_l = ml2;
            if (mr2 > pmax_r) pmax_r = mr2;
        }
        float dbl = (pmax_l > 1e-10f) ? (10.0f * log10f(pmax_l / 4096.0f)) : -66.0f;
        float dbr = (pmax_r > 1e-10f) ? (10.0f * log10f(pmax_r / 4096.0f)) : -66.0f;
        float nl  = (dbl + 60.0f) / 60.0f;
        float nr  = (dbr + 60.0f) / 60.0f;
        if (nl < 0.0f) nl = 0.0f;
        if (nl > 1.0f) nl = 1.0f;
        if (nr < 0.0f) nr = 0.0f;
        if (nr > 1.0f) nr = 1.0f;
        norm_l[b] = nl;
        norm_r[b] = nr;
    }

    spec_state_t  *sp     = is_output ? &g_spec_out : &g_spec_in;
    const uint32_t now_ms = to_ms_since_boot(get_absolute_time());
    uint32_t       dt_ms  = (sp->last_ms != 0u && now_ms >= sp->last_ms)
                                ? (now_ms - sp->last_ms) : 33u;
    if (dt_ms > 250u) dt_ms = 250u;
    sp->last_ms = now_ms;
    const float decay    = 0.0014f * (float)dt_ms;
    const float pk_decay = 0.0007f * (float)dt_ms;

    const uint8_t lbl = wide_gray_label();
    const uint8_t mid = wide_gray_mid();

    /* Stereo-Spektrum: oben L (y=15..34), unten R (y=37..56), ohne Titelzeile */
    wide_micro_text(131u, 22u, "L", mid);
    wide_spectrum_draw_ch(34u, 20u, sp->val_l, sp->pk_l, sp->hold_l_ms,
                          norm_l, now_ms, decay, pk_decay);

    wide_micro_text(131u, 44u, "R", mid);
    wide_spectrum_draw_ch(56u, 20u, sp->val_r, sp->pk_r, sp->hold_r_ms,
                          norm_r, now_ms, decay, pk_decay);

    /* Dynamische 3x5-Frequenzskala (y=58..62), exakt passend zu Fs (Input) bzw. Fs*OSR (Output) */
    char f0[12], f1[12], f2[12], f3[12];
    format_freq_micro(fs_hz / UI_FFT_N,             f0, sizeof(f0)); /* b=0  (k=1)   */
    format_freq_micro((fs_hz * 11u) / UI_FFT_N,     f1, sizeof(f1)); /* b=10 (k=11)  */
    format_freq_micro((fs_hz * 44u) / UI_FFT_N,     f2, sizeof(f2)); /* b=19 (k=44)  */
    format_freq_micro(fs_hz / 2u,                   f3, sizeof(f3)); /* b=27 (Nyq)   */
    wide_micro_text(137u, 58u, f0, lbl);
    wide_micro_text(177u, 58u, f1, lbl);
    wide_micro_text(211u, 58u, f2, lbl);
    const unsigned x3 = 250u - (unsigned)strlen(f3) * 4u;
    wide_micro_text(x3,   58u, f3, mid);
}

static float read_cpu_temp_c(void) {
    static bool     s_temp_sensor_enabled = false;
    static bool     s_ema_initialized     = false;
    static float    s_temp_ema_c          = 0.0f;
    static uint32_t s_last_ms             = 0u;
    if (!s_temp_sensor_enabled) {
        adc_set_temp_sensor_enabled(true);
        s_temp_sensor_enabled = true;
    }
    adc_select_input(ADC_TEMPERATURE_CHANNEL_NUM);
    (void)adc_read(); /* Einschwingen nach Kanalwechsel */
    uint32_t sum = 0u;
    for (unsigned i = 0u; i < 16u; ++i) {
        sum += adc_read();
    }
    const float volts = (float)sum * (3.3f / (4096.0f * 16.0f));
    const float raw_c = 27.0f - (volts - 0.706f) / 0.001721f;

    /* 5-Sekunden-Glaettung (zeitadaptiver EMA mit tau = 5000 ms) */
    const uint32_t now_ms = to_ms_since_boot(get_absolute_time());
    if (!s_ema_initialized) {
        s_temp_ema_c      = raw_c;
        s_ema_initialized = true;
    } else {
        const uint32_t dt_ms = now_ms - s_last_ms;
        float alpha = (float)dt_ms / 5000.0f;
        if (alpha < 0.005f) alpha = 0.005f;
        if (alpha > 1.0f)   alpha = 1.0f;
        s_temp_ema_c += alpha * (raw_c - s_temp_ema_c);
    }
    s_last_ms = now_ms;
    return s_temp_ema_c;
}

static void wide_status(const dspmax_runtime_config_t *cfg, const audio_engine_status_t *st,
                        const siggen_config_t *sg) {
    char title[24], value[40];
    const bool gen = cfg->input_source == DSPMAX_INPUT_SIGGEN;
    const char *names[] = {"INPUT", "OUTPUT", "PLAY", "CLOCK", "SYSTEM"};
    const uint8_t pg = (g_home_page < 5u) ? g_home_page : 0u;
    snprintf(title, sizeof(title), "%s  %u/5", names[pg], (unsigned)(pg + 1u));
    wide_header(title,
                gen ? "GEN"
                    : (st->hdcd_active ? (st->hdcd_pe_active ? "HDCD+" : "HDCD")
                                       : (st->rx_locked ? "LOCK" : "WAIT")));
    const unsigned rate = cfg->sample_rate_hz;
    const unsigned out  = rate * cfg->osr_factor;
    if (pg == 0u) {
        /* Seite 1/5: Input -> links L/R Input-VU, rechts Input Stereo-Spektrum (0..Fs/2) */
        wide_divider(127);
        wide_vu_panel(false);
        wide_spectrum_panel(false, rate);
    } else if (pg == 1u) {
        /* Seite 2/5: Output -> links L/R DAC-Output-VU, rechts DAC-Output Stereo-Spektrum (0..OSR*Fs/2) */
        wide_divider(127);
        wide_vu_panel(true);
        wide_spectrum_panel(true, out);
    } else if (pg == 2u) {
        /* Seite 3/5: Wiedergabe-, Filter-, DAC- & HiFi-Optionen */
        wide_divider(127);
        wide_field(0, 0, gen ? "GEN" : "INPUT",
                   gen ? siggen_wave_short(sg->wave) : input_name(cfg->input_source));
        snprintf(value, sizeof(value), "%u.%u kHz", rate / 1000u, rate / 100u % 10u);
        wide_field(0, 1, "RATE", value);
        if (cfg->osr_factor == DSPMAX_OSR_1X) {
            snprintf(value, sizeof(value), "1x NOS");
        } else {
            snprintf(value, sizeof(value), "%ux %u.%u kHz",
                     cfg->osr_factor, out / 1000u, out / 100u % 10u);
        }
        wide_field(0, 2, "OUT", value);
        if (cfg->osr_factor == DSPMAX_OSR_1X) {
            wide_field(0, 3, "FILTER", "Bypass");
        } else {
            format_filter_name(cfg->filter_mode, cfg->dac_mode, value, sizeof(value));
            wide_field(0, 3, "FILTER", value);
        }
        wide_field(0, 4, "DAC", dac_short(cfg->dac_mode));

        snprintf(value, sizeof(value), "%ub  NS %s", cfg->output_bits, shaper_short(cfg->shaper_order));
        wide_field(1, 0, "FORMAT", value);
        wide_field(1, 1, "HDCD", st->hdcd_active ? (st->hdcd_pe_active ? "LOCK +PE" : "LOCKED")
                                                 : hdcd_short(cfg->hdcd_mode));
        wide_field(1, 2, "DE-EMPH", st->deemph_active ? "ACTIVE" : deemph_short(cfg->deemph_mode));
        snprintf(value, sizeof(value), "%s %s", cfg->invert_phase ? "180" : "0deg",
                 cfg->dc_blocker ? "DC" : "");
        wide_field(1, 3, "PHASE", value);
        if (cfg->crossfeed) {
            wide_field(1, 4, "STAGE", "Crossfeed ON");
        } else if (cfg->balance_half_db != 0) {
            snprintf(value, sizeof(value), "%+.1f dB", (double)cfg->balance_half_db * 0.5);
            wide_field(1, 4, "BALANCE", value);
        } else {
            wide_field(1, 4, "BALANCE", "Center");
        }
    } else if (pg == 3u) {
        /* Seite 4/5: Taktung, DEM & RX-Puffer */
        wide_divider(127);
        wide_field(0, 0, "CLOCK", st->ext_tcxo_detected ? "EXT TCXO" : "INT PLL");
        wide_field(0, 1, "MCLK", !cfg->mclk_out_enabled ? "OFF" :
                   st->clk_family == DSPMAX_CLK_FAMILY_44K ? "11.2896 MHz" : "12.288 MHz");
        snprintf(value, sizeof(value), "%+.1f ppm", (double)st->vcxo_trim_ppm);
        wide_field(0, 2, cfg->clk_mode == DSPMAX_CLK_SYNC_SLAVE ? "SYNC" : "VCXO", value);
        snprintf(value, sizeof(value), "%s %s", dem_short(cfg->dem_mode),
                 cfg->dem_mode == DSPMAX_DEM_OFF ? "" : dem_spread_short(cfg->dem_spread));
        wide_field(0, 3, "DEM", value);
        wide_field(0, 4, "AUTO FS", cfg->auto_fs ? "ON" : "OFF");

        snprintf(value, sizeof(value), "%s / %s", cfg->dither_enabled ? "ON" : "OFF",
                   cfg->slew_limit ? "LIM" : "OFF");
        wide_field(1, 0, "DITH/SLW", value);
        snprintf(value, sizeof(value), "%lu/%u", (unsigned long)st->dma_rx_level,
                   cfg->fifo_target_frames);
        wide_field(1, 1, "RX FIFO", gen ? "--" : value);
        snprintf(value, sizeof(value), "%.2f ms", (double)st->latency_ms);
        wide_field(1, 2, "LATENCY", value);
        snprintf(value, sizeof(value), "%lu Hz", (unsigned long)st->detected_fs_hz);
        wide_field(1, 3, "DET FS", st->detected_fs_hz ? value : "--");
        if (gen) {
            snprintf(value, sizeof(value), "%.0fHz %.0fdB %s", (double)sg->freq_hz,
                     (double)sg->level_dbfs, siggen_ch_short(sg->channel));
            wide_field(1, 4, "SG", value);
        } else {
            snprintf(value, sizeof(value), "%lu / %lu",
                     (unsigned long)st->dma_rx_underruns, (unsigned long)st->dma_rx_overruns);
            wide_field(1, 4, "UR / OR", value);
        }
    } else {
        /* Seite 5/5: RP2350 System, CPU, Steuerung & Temperatur */
        wide_divider(127);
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
        wide_field(1, 2, "CONTROL", cfg->vol_pot_enabled ? "Pot + Enc" : "Encoder");
        snprintf(value, sizeof(value), "%lu / %lu",
                 (unsigned long)st->core1_timeouts, (unsigned long)st->late_refills);
        wide_field(1, 3, "C1 / LATE", value);
        snprintf(value, sizeof(value), "%.1f C", (double)read_cpu_temp_c());
        wide_field(1, 4, "CPU TEMP", value);
    }
}

/* Persistent context beside the scrollable list. */
static void wide_sidebar(void) {
    dspmax_runtime_config_t cfg;
    audio_engine_status_t st;
    char value[24];
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    const uint8_t lbl = wide_gray_label();
    wide_divider(146);
    oled_text(g_oled, 154, 15, cfg.input_source == DSPMAX_INPUT_SIGGEN ? "GENERATOR" :
              st.rx_locked ? "INPUT LOCKED" : "WAITING FOR IN", lbl, 0);
    snprintf(value, sizeof(value), "%u.%u kHz  %ux", (unsigned)(cfg.sample_rate_hz/1000),
             (unsigned)(cfg.sample_rate_hz/100%10), cfg.osr_factor);
    oled_draw_str(g_oled, 154, 25, value, false);
    oled_draw_str(g_oled, 154, 35, dac_short(cfg.dac_mode), false);
    oled_text(g_oled, 154, 45, cfg.vol_pot_enabled ? "POT + ENCODER" : "ENCODER", lbl, 0);
    snprintf(value, sizeof(value), "%u%%", st.cpu_load_pct);
    oled_text(g_oled, 154, 55, "CPU", lbl, 0);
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
                        (st.hdcd_active ? "HDCD" : (st.rx_locked ? "LOCK" : "WAIT"));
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

        char flt_lbl[24];
        format_filter_name(cfg.filter_mode, cfg.dac_mode, flt_lbl, sizeof(flt_lbl));
        snprintf(line, sizeof(line), "FLT: %-16s", cfg.osr_factor == DSPMAX_OSR_1X ? "NOS (1x)" : flt_lbl);
        oled_draw_str(g_oled, 0u, 22u, line, false);

        snprintf(line, sizeof(line), "DAC: %-16s", dac_short(cfg.dac_mode));
        oled_draw_str(g_oled, 0u, 32u, line, false);

        snprintf(line, sizeof(line), "FS : %uk %ux %ub",
                 (unsigned)((cfg.sample_rate_hz / 1000u) & 0xFFu),
                 (unsigned)(cfg.osr_factor & 0x1Fu),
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
    const bool bal_4pin   = dac_is_4pin_bal(cfg.dac_mode);
    const bool dem_active = (cfg.dem_mode != DSPMAX_DEM_OFF);
    const bool is_44k     = (tcxo_family_for_fs(cfg.sample_rate_hz) == DSPMAX_CLK_FAMILY_44K);
    const float mclk_mhz  = is_44k ? 11.2896f : 12.2880f;

    const char *left_fn  = "DOL (Left Data)";
    const char *right_fn  = "DOR (Right Data)";
    const char *gp14_fn = "BCKO (Bit Clock)";
    const char *gp15_fn = "WCKO / LE";

    if (cfg.dac_mode == DSPMAX_DAC_I2S_16 || cfg.dac_mode == DSPMAX_DAC_I2S_32) {
        left_fn  = "I2S DATA (L/R)";
        right_fn = "UNUSED";
        gp14_fn  = (cfg.dac_mode == DSPMAX_DAC_I2S_16) ? "BCK (32*OSR*Fs)" : "BCK (64*OSR*Fs)";
        gp15_fn  = "WS (OSR*Fs)";
    } else if (cfg.dac_mode == DSPMAX_DAC_I2S_16_BAL || cfg.dac_mode == DSPMAX_DAC_I2S_32_BAL) {
        left_fn  = "DATA_L (+L / -L I2S)";
        right_fn = "DATA_R (+R / -R I2S)";
        gp14_fn  = (cfg.dac_mode == DSPMAX_DAC_I2S_16_BAL) ? "BCK (32*OSR*Fs)" : "BCK (64*OSR*Fs)";
        gp15_fn  = "WS (OSR*Fs)";
    } else if (cfg.dac_mode == DSPMAX_DAC_TDA1541_SIM) {
        left_fn  = "DATA_L (16b OffBin)";
        right_fn = "DATA_R (16b OffBin)";
        gp14_fn  = "BCK";
        gp15_fn  = "LE (Latch Enable)";
    } else if (cfg.dac_mode == DSPMAX_DAC_TDA1541_SIM_BAL) {
        left_fn  = "+DATA_L (16b OffBin)";
        right_fn = "+DATA_R (16b OffBin)";
        gp14_fn  = "BCK";
        gp15_fn  = "LE (Latch Enable)";
    } else if (cfg.dac_mode == DSPMAX_DAC_TDA1541_STAG) {
        left_fn  = "DATA_L (Staggered)";
        right_fn = "DATA_R (Staggered)";
        gp14_fn  = "BCK";
        gp15_fn  = "WS (4*Fs)";
    } else if (cfg.dac_mode == DSPMAX_DAC_TDA1540 || cfg.dac_mode == DSPMAX_DAC_TDA1540_BAL) {
        left_fn  = bal_4pin ? "+DATA_L (14b OffBin)" : "DATA_L (14b OffBin)";
        right_fn = bal_4pin ? "+DATA_R (14b OffBin)" : "DATA_R (14b OffBin)";
        gp14_fn  = "CL (Bit Clock)";
        gp15_fn  = "LE (Latch Enable)";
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
    const bool bal_4pin   = dac_is_4pin_bal(cfg.dac_mode);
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
        if (cfg.dac_mode == DSPMAX_DAC_I2S_16 || cfg.dac_mode == DSPMAX_DAC_I2S_16_BAL ||
            cfg.dac_mode == DSPMAX_DAC_I2S_32 || cfg.dac_mode == DSPMAX_DAC_I2S_32_BAL) {
            const uint32_t bck_mul = (cfg.dac_mode == DSPMAX_DAC_I2S_16 || cfg.dac_mode == DSPMAX_DAC_I2S_16_BAL) ? 32u : 64u;
            const bool is_bal_i2s  = (cfg.dac_mode == DSPMAX_DAC_I2S_16_BAL || cfg.dac_mode == DSPMAX_DAC_I2S_32_BAL);
            const float bck_mhz = (float)(out_fs * bck_mul) / 1000000.0f;
            const float ws_khz  = (float)out_fs / 1000.0f;
            snprintf(dyn[0], sizeof(dyn[0]), is_bal_i2s ? "P21 GP16:DATA_L +/-" : "P21 GP16:I2S DATA");
            snprintf(dyn[1], sizeof(dyn[1]), is_bal_i2s ? "P22 GP17:DATA_R +/-" : "P22 GP17:UNUSED");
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

static void print_uart_credits(void) {
    printf("\n=== DSPMax (PMD100-Edition) Credits ===\n");
    printf("  Concept & Author : Markus Weissenboeck (c) 2026\n");
    printf("  License          : All Rights Reserved - Non-Commercial\n");
    printf("  Platform         : Raspberry Pi Pico 2 (RP2350 Dual-Core Cortex-M33 @ 512 MHz)\n");
    printf("  DSP Engine       : 64-bit 8x FIR, 5th-Order Chebyshev NS, HDCD, 8x De-Emphasis\n");
    printf("  Legacy Filters   : SAA7030 (TDA1540), SAA7220 (TDA1541), SM5847 (24b BB/I2S)\n");
    printf("  Interfaces       : PIO I2S / S/PDIF / BurrBrown / TDA1541 / TDA1540, Dual-TCXO\n");
    printf("  AI Co-Dev        : Antigravity (Google DeepMind)\n\n");
}

static void oled_render_credits(void) {
    oled_clear(g_oled);
    const uint8_t pg = g_credits_page & 1u;
#ifdef DSPMAX_SSD1322
    const uint8_t lbl = wide_gray_label();
    const uint8_t mid = wide_gray_mid();
    wide_header("Credits", pg == 0u ? "1/2" : "2/2");
    wide_divider(127);
    if (pg == 0u) {
        oled_text(g_oled, 3,   15, "DSPMax (PMD100-Ed.)", 15, 0);
        oled_text(g_oled, 3,   25, "Concept & Author:", lbl, 0);
        oled_text(g_oled, 3,   35, "Markus Weissenboeck", 15, 0);
        oled_text(g_oled, 3,   45, "(c) 2026 All Rights", mid, 0);
        oled_text(g_oled, 3,   55, "Non-Commercial", lbl, 0);

        oled_text(g_oled, 133, 15, "RP2350 Dual-Core M33", 15, 0);
        oled_text(g_oled, 133, 25, "512 MHz / 64-bit DSP", mid, 0);
        oled_text(g_oled, 133, 35, "8x FIR + 5th-Ord NS", mid, 0);
        oled_text(g_oled, 133, 45, "HDCD + S/PDIF + FFT", mid, 0);
        oled_text(g_oled, 133, 55, "Turn: 2/2  Btn: Back", lbl, 0);
    } else {
        oled_text(g_oled, 3,   15, "Platform: Pico 2 SDK", 15, 0);
        oled_text(g_oled, 3,   25, "Filters: Kaiser/PM", mid, 0);
        oled_text(g_oled, 3,   35, "Legacy: SAA7030/7220", mid, 0);
        oled_text(g_oled, 3,   45, "        SM5847 (24b)", mid, 0);
        oled_text(g_oled, 3,   55, "AI Dev: Antigravity", 15, 0);

        oled_text(g_oled, 133, 15, "PIO I2S/TDA/BB DACs", mid, 0);
        oled_text(g_oled, 133, 25, "Dual-TCXO Soft-VCXO", mid, 0);
        oled_text(g_oled, 133, 35, "8x Redbook De-Emph", mid, 0);
        oled_text(g_oled, 133, 45, "SSD1322 4-bit Gray", mid, 0);
        oled_text(g_oled, 133, 55, "Turn: 1/2  Btn: Back", lbl, 0);
    }
#else
    char hdr[24];
    snprintf(hdr, sizeof(hdr), "CREDITS (%u/2)", (unsigned)(pg + 1u));
    oled_fill_rect(g_oled, 0u, 0u, OLED_WIDTH, 10u, true);
    oled_draw_str(g_oled, 1u, 1u, hdr, true);
    if (pg == 0u) {
        oled_draw_str(g_oled, 2u, 13u, "DSPMax (PMD100-Ed.)", false);
        oled_draw_str(g_oled, 2u, 23u, "Markus Weissenboeck", false);
        oled_draw_str(g_oled, 2u, 33u, "(c) 2026 Non-Comm.", false);
        oled_draw_str(g_oled, 2u, 43u, "RP2350 Dual-Core DSP", false);
        oled_draw_str(g_oled, 2u, 53u, "Turn:2/2  Btn:Back", false);
    } else {
        oled_draw_str(g_oled, 2u, 13u, "Pico 2 SDK / ARM M33", false);
        oled_draw_str(g_oled, 2u, 23u, "8x FIR + 5th-Ord NS", false);
        oled_draw_str(g_oled, 2u, 33u, "HDCD + S/PDIF + FFT", false);
        oled_draw_str(g_oled, 2u, 43u, "AI Dev: Antigravity", false);
        oled_draw_str(g_oled, 2u, 53u, "Turn:1/2  Btn:Back", false);
    }
#endif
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
    } else if (g_state == MENU_STATE_CREDITS) {
        oled_render_credits();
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
            static const menu_state_t k_sub[12] = {
                MENU_STATE_INPUT, MENU_STATE_VOLUME, MENU_STATE_SIGGEN,
                MENU_STATE_SAMPLERATE, MENU_STATE_OSR, MENU_STATE_FILTER,
                MENU_STATE_AUDIO_OPTS, MENU_STATE_DAC, MENU_STATE_CLOCKING,
                MENU_STATE_DEM, MENU_STATE_SLEW, MENU_STATE_DISPLAY
            };
            if (idx < 12u) {
                menu_transition(k_sub[idx], echo_uart);
            } else if (idx == 12u) {
                g_pinout_page = 0u;
                g_state       = MENU_STATE_PINOUT;
                g_oled_dirty  = true;
                if (echo_uart) {
                    print_uart_pinout();
                }
            } else if (idx == 13u) {
                event_log_clear_alert();
                g_scroll     = 0u;
                g_state      = MENU_STATE_EVENTS;
                g_oled_dirty = true;
                if (echo_uart) {
                    event_log_print_uart();
                }
            } else if (idx == 14u) {
                do_save_config();
                menu_transition(MENU_STATE_MAIN, echo_uart);
            } else if (idx == 15u) {
                print_uart_status();
                menu_transition(MENU_STATE_IDLE, false);
            } else {
                g_credits_page = 0u;
                g_state        = MENU_STATE_CREDITS;
                g_oled_dirty   = true;
                if (echo_uart) {
                    print_uart_credits();
                }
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

        case MENU_STATE_FILTER: {
            audio_engine_set_filter(filter_profiles[idx].id);
            dspmax_runtime_config_t cfg;
            audio_engine_get_config(&cfg);
            char fname[24];
            format_filter_name(filter_profiles[idx].id, cfg.dac_mode, fname, sizeof(fname));
            printf("OK: Filter = %s\n", fname);
            menu_transition(MENU_STATE_MAIN, echo_uart);
            break;
        }

        case MENU_STATE_DAC:
            apply_dac_with_feedback((dspmax_dac_mode_t)idx);
            menu_transition(MENU_STATE_MAIN, echo_uart);
            break;

        case MENU_STATE_AUDIO_OPTS: {
            dspmax_runtime_config_t cfg;
            audio_engine_get_config(&cfg);
            if (idx < 5u) {
                apply_bits_with_feedback(k_word_bits[idx]);
            } else if (idx == 5u) {
                apply_dither_with_feedback(!cfg.dither_enabled);
            } else if (idx == 6u) {
                apply_shaper_with_feedback((uint8_t)((cfg.shaper_order + 1u) % 6u));
            } else if (idx == 7u) {
                const dspmax_hdcd_mode_t next = (dspmax_hdcd_mode_t)(((uint8_t)cfg.hdcd_mode + 1u) % 3u);
                audio_engine_set_hdcd_mode(next);
                printf("OK: HDCD = %s\n", hdcd_short(next));
                g_oled_dirty = true;
            } else if (idx == 8u) {
                const dspmax_deemph_mode_t next = (dspmax_deemph_mode_t)(((uint8_t)cfg.deemph_mode + 1u) % 3u);
                audio_engine_set_deemph_mode(next);
                printf("OK: De-Emphasis = %s\n", deemph_short(next));
                g_oled_dirty = true;
            } else if (idx == 9u) {
                audio_engine_set_invert_phase(!cfg.invert_phase);
                printf("OK: Phase = %s\n", !cfg.invert_phase ? "180 deg INV" : "0 deg");
                g_oled_dirty = true;
            } else if (idx == 10u) {
                int8_t next = (cfg.balance_half_db >= 6) ? -6 : (int8_t)(cfg.balance_half_db + 1);
                audio_engine_set_balance_half_db(next);
                printf("OK: Balance = %+.1f dB\n", (double)next * 0.5);
                g_oled_dirty = true;
            } else if (idx == 11u) {
                audio_engine_set_dc_blocker(!cfg.dc_blocker);
                printf("OK: DC Blocker = %s\n", !cfg.dc_blocker ? "ON (3Hz)" : "OFF");
                g_oled_dirty = true;
            } else if (idx == 12u) {
                audio_engine_set_crossfeed(!cfg.crossfeed);
                printf("OK: Crossfeed = %s\n", !cfg.crossfeed ? "ON" : "OFF");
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
        }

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

        case MENU_STATE_DISPLAY: {
            dspmax_runtime_config_t cfg;
            audio_engine_get_config(&cfg);
            if (idx == 0u) {
                static const uint8_t k_bri[6] = { 10u, 20u, 40u, 60u, 80u, 100u };
                uint8_t next = 100u;
                for (unsigned i = 0u; i < 6u; ++i) {
                    if (cfg.oled_brightness <= k_bri[i]) {
                        next = k_bri[(i + 1u) % 6u];
                        break;
                    }
                }
                audio_engine_set_display(next, cfg.oled_dim_timeout_s, cfg.oled_burnin_prot);
                g_oled_dimmed = false;
                ui_display_apply_brightness();
                printf("OK: Display Brightness = %u%%\n", (unsigned)next);
            } else if (idx == 1u) {
                static const uint16_t k_dim[6] = { 0u, 15u, 30u, 60u, 120u, 300u };
                uint16_t next = 0u;
                for (unsigned i = 0u; i < 6u; ++i) {
                    if (cfg.oled_dim_timeout_s == k_dim[i]) {
                        next = k_dim[(i + 1u) % 6u];
                        break;
                    }
                }
                audio_engine_set_display(cfg.oled_brightness, next, cfg.oled_burnin_prot);
                g_oled_dimmed = false;
                ui_display_apply_brightness();
                printf("OK: Display Auto-Dim = %us\n", (unsigned)next);
            } else if (idx == 2u) {
                const bool next = !cfg.oled_burnin_prot;
                audio_engine_set_display(cfg.oled_brightness, cfg.oled_dim_timeout_s, next);
                if (!next && g_oled) {
                    oled_set_pixel_shift(g_oled, 0, 0);
                    g_orbit_step = 0u;
                }
                printf("OK: OLED Burn-In Protection = %s\n", next ? "Orbit (2D Pixel-Shift)" : "OFF");
            }
            g_oled_dirty = true;
            if (echo_uart) {
                print_uart_menu(MENU_STATE_DISPLAY);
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
        const uint8_t num_pages = (OLED_WIDTH == 256u) ? 5u : 3u;
        if (ev == ENC_EVENT_CW || ev == ENC_EVENT_CCW) {
            /* Default auf allen Home-Seiten: Encoder regelt direkt die Lautstaerke */
            uint8_t step = audio_engine_get_volume_step();
            if (ev == ENC_EVENT_CW) {
                if (step < DSPMAX_VOL_STEPS_MAX) step++;
                audio_engine_set_mute(false);
            } else {
                if (step > 0u) step--;
            }
            g_vol_dim_active = false;
            audio_engine_set_volume_step(step);
            g_oled_dirty = true;
        } else if (ev == ENC_EVENT_PRESS_SHORT) {
            /* Kurzdruck schaltet zyklisch durch die Haupt-Anzeigen (1/4 .. 4/4) */
            g_home_page  = (uint8_t)((g_home_page + 1u) % num_pages);
            g_oled_dirty = true;
        } else if (ev == ENC_EVENT_PRESS_LONG) {
            /* Langdruck (> 2 s) oeffnet das Einstellmenue */
            menu_transition(MENU_STATE_MAIN, false);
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

    if (g_state == MENU_STATE_CREDITS) {
        if (ev == ENC_EVENT_CW || ev == ENC_EVENT_CCW) {
            g_credits_page ^= 1u;
            g_oled_dirty    = true;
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
        case UART_CMD_SET_HDCD:
            audio_engine_set_hdcd_mode(cmd->arg.hdcd_mode);
            printf("OK: HDCD = %s\n", hdcd_short(cmd->arg.hdcd_mode));
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_DEEMPH:
            audio_engine_set_deemph_mode(cmd->arg.deemph_mode);
            printf("OK: De-Emphasis = %s\n", deemph_short(cmd->arg.deemph_mode));
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_PHASE:
            audio_engine_set_invert_phase(cmd->arg.flag);
            printf("OK: Phase = %s\n", cmd->arg.flag ? "180 deg INV" : "0 deg");
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_DC_BLOCK:
            audio_engine_set_dc_blocker(cmd->arg.flag);
            printf("OK: DC Blocker = %s\n", cmd->arg.flag ? "ON" : "OFF");
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_CROSSFEED:
            audio_engine_set_crossfeed(cmd->arg.flag);
            printf("OK: Crossfeed = %s\n", cmd->arg.flag ? "ON" : "OFF");
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_METER:
            audio_engine_set_meter_mode(cmd->arg.meter_mode);
            printf("OK: Meter = %s\n", cmd->arg.meter_mode == DSPMAX_METER_SPECTRUM ? "Spectrum" : "VU");
            g_oled_dirty = true;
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
    g_oled_dimmed        = false;
    g_last_activity_ms   = to_ms_since_boot(get_absolute_time());
    g_next_orbit_ms      = g_last_activity_ms + 45000u;
    g_orbit_step         = 0u;
    g_next_oled_refresh  = make_timeout_time_ms(250);
    g_next_uart_diag     = make_timeout_time_ms(2000);
    g_ui_initialized     = true;
    ui_display_apply_brightness();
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

    /* 1a. Poll menu rotary encoder + pushbutton (>2 s fuer Menue auf Home, 700 ms im Menue) */
    if (g_enc) {
        rotary_encoder_set_long_press_ms(g_enc, (g_state == MENU_STATE_IDLE) ? 2000u : 700u);
        rotary_event_t ev = rotary_encoder_poll(g_enc);
        if (ev != ENC_EVENT_NONE) {
            ui_display_wake();
            handle_encoder_event(ev);
        }
    }

    /* 1b. Poll 10k linear potentiometer (ADC2) when enabled */
    if (g_vol_pot) {
        uint8_t step = 0u;
        if (volume_pot_poll(g_vol_pot, &step)) {
            ui_display_wake();
            g_vol_dim_active = false;
            audio_engine_set_volume_step(step);
            g_oled_dirty = true;
        }
    }

    /* 2. USART-Parser abfragen */
    if (g_uart) {
        uart_cmd_t cmd;
        if (uart_parser_poll(g_uart, &cmd)) {
            ui_display_wake();
            handle_uart_cmd(&cmd);
        }
    }

    /* 2b. Display Auto-Dim & 2D-Pixel-Shift Burn-In-Schutz */
    ui_display_poll_power_and_burnin();

    /* 3. OLED bei Aenderung sofort, auf SSD1322 Seite 1/5 & 2/5 mit ~30 Hz (VU+FFT), sonst 250 ms */
    if (g_oled && g_oled->present) {
        if (g_oled_dirty || ((OLED_WIDTH == 256 || g_state == MENU_STATE_IDLE) && time_reached(g_next_oled_refresh))) {
            const uint32_t period_ms = (OLED_WIDTH == 256u && g_state == MENU_STATE_IDLE && g_home_page <= 1u)
                                           ? 33u : 250u;
            g_next_oled_refresh = make_timeout_time_ms(period_ms);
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
