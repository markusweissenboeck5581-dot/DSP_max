# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
"""Drive the firmware menu with encoder events and recording audio setters."""
from pathlib import Path
import subprocess
import tempfile

ui = Path("src/ui_menu.c").read_text()


def section(first, end, source=ui):
    start = source.index(first)
    return source[start:source.index(end, start)]


stub = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "ui_choice.h"
#include "dac_format.h"
#include "audio_engine.h"
#include "york_sync.h"
#include "filter_profiles.h"
"""
for header in ["ui_menu", "rotary_encoder"]:
    text = Path("src", header+".h").read_text()
    stub += section("typedef enum {", ";", text) + ";\n"
stub += section("static menu_state_t", "static bool              g_diag_enabled")
stub += r"""
enum { OLED_VISIBLE_ROWS = 5 };
static bool g_oled_dimmed, g_vol_pot, g_oled;
static int g_orbit_step;
static dspmax_runtime_config_t model;
static audio_engine_status_t status;
static siggen_config_t generator;
static unsigned writes;
#define event_log_count() 0u
#define event_log_clear_alert() ((void)0)
#define event_log_print_uart() ((void)0)
#define print_uart_menu(s) ((void)0)
#define print_uart_credits() ((void)0)
#define print_uart_pinout() ((void)0)
#define print_uart_status() ((void)0)
#define do_save_config() ((void)0)
#define oled_set_pixel_shift(...) ((void)0)
#define volume_pot_set_enabled(...) ((void)0)
#define volume_pot_set_filter_mode(...) ((void)0)
#define ui_display_apply_brightness() ((void)0)
#define tcxo_family_for_fs(x) DSPMAX_CLK_FAMILY_44K
#define audio_engine_rescan_tcxo() true
#define audio_engine_get_volume_db() (-6.0f)
#define audio_engine_get_volume_step() model.volume_step
#define audio_engine_sync_ready() (word_sync_source(model.clk_source) && status.word_sync_ready)
#define audio_engine_get_dem_hz() 0.0f
"""
stub += section("static uint8_t dac_mode_default_bits", "static bool is_valid_sample_rate",
                Path("src/audio_engine.c").read_text())
stub += r"""
#define audio_engine_max_bits_for(dac) dac_mode_default_bits(dac)
#define audio_engine_max_osr_for(dac,fs) (model.dac_profile == DP_TDA1541A || model.dac_profile == DP_TDA1541 ? \
    dac_limit_osr(model.dac_profile,fs,8)*(tda1541a_can_experiment(&model) ? 2 : 1) : 8)
void audio_engine_get_config(dspmax_runtime_config_t *out) { *out = model; }
void audio_engine_get_status(audio_engine_status_t *out) { *out = status; }
void audio_engine_get_siggen_config(siggen_config_t *out) { *out = generator; }
#define SET(field,x) do { ++writes; field = (x); } while (0)
#define audio_engine_set_input(x) SET(model.input_source,x)
#define audio_engine_set_filter(x) SET(model.filter_mode,x)
void audio_engine_set_dac_mode(dspmax_dac_mode_t x) {
    model.dac_profile = model.dac_bck = 0;
    model.output_bits = dac_bits_after_switch(x, &model, dac_mode_default_bits(x));
    SET(model.dac_mode,x);
}
void audio_engine_set_dac_profile(dspmax_dac_mode_t x, unsigned id, unsigned clock) {
    assert(dac_profile_matches(id,x));
    audio_engine_set_dac_mode(x);
    model.dac_profile = id;
    model.dac_bck = clock;
}
#define audio_engine_set_dither(x) SET(model.dither_enabled,x)
#define audio_engine_set_sample_rate(x) SET(model.sample_rate_hz,x)
#define audio_engine_set_mclk_out(x) SET(model.mclk_out_enabled,x)
#define audio_engine_set_mute(x) SET(status.muted,x)
#define audio_engine_set_volume_db(x) SET(model.volume_step,45)
#define audio_engine_set_siggen_freq(x) SET(generator.freq_hz,x)
#define audio_engine_set_siggen_level_db(x) SET(generator.level_dbfs,x)
#define audio_engine_set_siggen_channel(x) SET(generator.channel,x)
void audio_engine_set_siggen_wave(siggen_wave_t x) {
    SET(generator.wave,x);
    model.input_source = x ? DSPMAX_INPUT_SIGGEN : DSPMAX_INPUT_I2S_SLAVE;
}
bool audio_engine_set_osr(uint8_t x) { SET(model.osr_factor,x); return true; }
bool audio_engine_set_output_bits(uint8_t x) { SET(model.output_bits,x); return true; }
bool audio_engine_set_profile(uint8_t x) { SET(model.latency_profile,x); return true; }
bool audio_engine_set_fifo_target(uint16_t x) { SET(model.fifo_target_frames,x); return true; }
bool audio_engine_set_vol_ramp_ms(uint8_t x) { SET(model.vol_ramp_ms,x); return true; }
void audio_engine_set_display(uint8_t b, uint16_t d, bool p) {
    SET(model.oled_brightness,b);
    model.oled_dim_timeout_s=d;
    model.oled_burnin_prot=p;
}
"""
for field in ("shaper_order hdcd_mode deemph_mode invert_phase balance_half_db dc_blocker "
              "crossfeed dem_mode dem_spread slew_limit clk_source clk_mode vcxo_bw auto_fs "
              "volume_step vol_pot_enabled vol_curve vol_pot_filter menu_hold_100ms").split():
    stub += f"#define audio_engine_set_{field}(x) SET(model.{field},x)\n"
stub += r"""
uint32_t audio_engine_get_menu_hold_ms(void) { return 100u * model.menu_hold_100ms; }
typedef unsigned uint;
typedef int repeating_timer_t;
typedef int64_t absolute_time_t;
static int64_t now_us;
static bool pressed;
#define get_absolute_time() now_us
#define gpio_get(pin) (!pressed)
#define absolute_time_diff_us(a,b) ((b)-(a))
#define save_and_disable_interrupts() 0u
#define restore_interrupts(x) ((void)(x))
"""
encoder = Path("src/rotary_encoder.c").read_text()
stub += section("typedef struct {", "void           rotary_encoder_init",
                Path("src/rotary_encoder.h").read_text())
stub += section("#define ENC_BTN_DEBOUNCE_US", "\n", encoder) + "\n"
stub += encoder[encoder.index("void rotary_encoder_set_long_press_ms"):]
stub += section("static const char *input_name", "static const char *dac_short")
stub += section("static const char *dac_short", "static const char *menu_title")
stub += section("static const char *profile_name", "/* Returns label")
stub += section("static const char *menu_title", "static const char *profile_name")
stub += "#ifndef DSPMAX_SSD1322\n" + section("static const char *compact_menu_title", "#endif") + "#endif\n"
stub += r"""
#define event_log_has_alert() false
enum { OLED_ROW_START_Y=13, OLED_ROW_PITCH_Y=10 };
static unsigned selected_y, drawn_rows;
static bool pinout_test, saw_bck, saw_wait, saw_20, saw_18;
static char selected_text[32];
static bool pixels[64][OLED_WIDTH];
static unsigned chosen;
#define oled_clear(o) do { memset(pixels,0,sizeof(pixels)); chosen=0; drawn_rows=0; } while(0)
#define oled_flush(o) assert(pinout_test ? (chosen==0 && drawn_rows==5) : (chosen == 1 && drawn_rows >= 2))
#define wide_sidebar() ((void)0)
#define wide_header(title,badge) assert(*(title))
#define compact_header(title,vol) assert(*(title))
#define oled_fill_rect(o,x,y,w,h,on) assert((x)+(w)<=OLED_WIDTH && (y)+(h)<=64)
#define oled_text(o,x,y,t,fg,bg) oled_draw_str(o,x,y,t,false)
static void oled_draw_str(bool screen, unsigned x, unsigned y, const char *t, bool inv) {
    (void)screen;
    assert(!strstr(t, "(null)"));
    saw_bck |= strcmp(t,"P19 GP14:BCK x24")==0;
    saw_20 |= strcmp(t,"P19 GP14:BCK x20")==0;
    saw_18 |= strcmp(t,"P19 GP14:BCK x18")==0;
    saw_wait |= strcmp(t,"P26 GP20:extMCLK WAIT")==0;
    unsigned w = 6*strlen(t);
    assert(w && x+w <= OLED_WIDTH && y+8 <= 64 && y >= 12);
    assert((y-13)%10 == 0 && x+w <= (OLED_WIDTH == 256 ? 143 : 128));
    if (x==2 || inv) ++drawn_rows;
    if (inv) {
        ++chosen;
        selected_y=y;
        snprintf(selected_text, sizeof(selected_text), "%s", t);
        assert(!strstr(t, "(null)"));
        if (g_edit.title || is_option_list(g_state))
            assert(x*2+w == (OLED_WIDTH == 256 ? 142 : 128));
    }
    for (unsigned j=y; j<y+8; ++j)
        for (unsigned i=x; i<x+w; ++i) {
            assert(!pixels[j][i]);
            pixels[j][i]=true;
        }
}
"""
stub += section("static void menu_item_label", "static void print_uart_status")
stub += section("enum { MENU_ROW_WIDTH", "static void print_uart_pinout")
stub += section("static void oled_render_pinout", "static void do_save_config")
stub += section("static void menu_transition", "static void handle_uart_cmd")
stub += r"""
#define push() handle_encoder_event(ENC_EVENT_PRESS_SHORT)
#define hold() handle_encoder_event(ENC_EVENT_PRESS_LONG)
#define cw() handle_encoder_event(ENC_EVENT_CW)
#define ccw() handle_encoder_event(ENC_EVENT_CCW)

static void reset(void) {
    model = (dspmax_runtime_config_t)DSPMAX_RUNTIME_CONFIG_DEFAULT;
    model.clk_source = DSPMAX_CLK_SRC_INTERNAL;
    model.dac_profile = DP_MANUAL;
    model.osr_factor = DSPMAX_OSR_8X;
    status = (audio_engine_status_t){0};
    generator = (siggen_config_t){.freq_hz=1000, .level_dbfs=-3};
    g_siggen_last_wave = SIGGEN_WAVE_SINE;
    g_vol_dim_active = false;
    writes = 0;
    menu_transition(MENU_STATE_IDLE, false);
    hold();
}

static void check_hold(unsigned ticks) {
    reset();
    hold();
    assert(g_state == MENU_STATE_IDLE);
    model.menu_hold_100ms = ticks;
    rotary_encoder_t enc = {0};
    rotary_encoder_set_long_press_ms(&enc, menu_long_press_ms());
    now_us = 0;
    pressed = true;
    assert(rotary_encoder_poll(&enc) == ENC_EVENT_NONE);
    now_us += ENC_BTN_DEBOUNCE_US;
    assert(rotary_encoder_poll(&enc) == ENC_EVENT_NONE);
    now_us += ticks * 100000 - 1;
    assert(rotary_encoder_poll(&enc) == ENC_EVENT_NONE);
    ++now_us;
    rotary_event_t event = rotary_encoder_poll(&enc);
    assert(event == ENC_EVENT_PRESS_LONG);
    handle_encoder_event(event);
    assert(g_state == MENU_STATE_MAIN && menu_long_press_ms() == 700);
    rotary_encoder_set_long_press_ms(&enc, menu_long_press_ms());
    now_us += 1000000;
    assert(rotary_encoder_poll(&enc) == ENC_EVENT_NONE);
    pressed = false;
    assert(rotary_encoder_poll(&enc) == ENC_EVENT_NONE);
    now_us += ENC_BTN_DEBOUNCE_US;
    assert(rotary_encoder_poll(&enc) == ENC_EVENT_NONE);
}

static void check_dac(void) {
    /* 1. DAC Type (Main idx 3): strictly alphabetical scrollable *-list of all DAC_MENU_COUNT visible profiles + Back */
    reset();
    g_cursor = 3; push();
    assert(g_state == MENU_STATE_DAC && g_cursor == current_row(MENU_STATE_DAC));
    assert(gui_count(MENU_STATE_DAC) == DAC_MENU_COUNT + 1u);
    for (unsigned r = 0; r + 1 < DAC_MENU_COUNT; ++r)
        assert(strcmp(dac_profiles[gui_item(MENU_STATE_DAC, r)].name,
                      dac_profiles[gui_item(MENU_STATE_DAC, r + 1)].name) < 0);
    for (unsigned r = 0; r < DAC_MENU_COUNT; ++r) {
        unsigned id = gui_item(MENU_STATE_DAC, r);
        assert(id != DP_AD1852);
        if (id == DP_MANUAL) continue;
        g_cursor = r;
        oled_render_menu();
        assert(strstr(selected_text, dac_profiles[id].name));
        push();
        assert(g_state == MENU_STATE_MAIN && g_cursor == 3);
        assert(model.dac_profile == id && model.dac_mode == dac_profiles[id].normal);
        /* Verify DAC Options (Main idx 4) starts with Filter & OSR, then adapts dynamically */
        g_cursor = 4; push();
        assert(g_state == MENU_STATE_AUDIO_OPTS);
        oled_render_menu();
        assert(gui_item(g_state, 0) == OPT_FILTER);
        assert(gui_item(g_state, 1) == OPT_OSR);
        unsigned third = gui_item(g_state, 2);
        assert(third != OPT_DAC_BALANCED);
        if (dac_bck_selectable(id)) assert(third == OPT_DAC_BCK);
        if (dac_bck_selectable(id)) {
            g_cursor = 2; oled_render_menu();
            assert(strstr(selected_text, "BCK"));
            push(); ccw(); push();
            assert(model.dac_bck == BCK_CONTINUOUS);
            g_cursor = 3;
            assert(gui_item(g_state,3)!=OPT_DAC_BALANCED);
            assert(model.dac_profile == id && model.dac_bck == BCK_CONTINUOUS);
        }
        for (unsigned r2=0;r2<gui_count(g_state);++r2) {
            unsigned item=gui_item(g_state,r2);
            assert(item!=OPT_DAC_BALANCED && item!=OPT_DEM && item!=OPT_DEM_SPREAD);
        }
        if (dac_is_multibit_no_mclk(id)) {
            model.clk_source=DSPMAX_CLK_SRC_EXT_MCLK;
            status.word_sync_ready=false;
            for (g_cursor=0;g_cursor<gui_count(g_state);++g_cursor) {
                unsigned item=gui_item(g_state,g_cursor);
                assert(item!=OPT_DEM_SPREAD);
                if (g_cursor==2) assert((item==OPT_DAC_BALANCED)==(id!=DP_PCM1704));
                if (item==OPT_DEM) assert(gp20_dem_profile(id));
                oled_render_menu();
            }
            status.word_sync_ready=true;
            assert((gui_item(g_state,2)==OPT_DAC_BALANCED)==(id!=DP_PCM1704));
            if (id==DP_TDA1541 || id==DP_TDA1541A || id==DP_TDA1540) {
                for (unsigned j=0;j<gui_count(g_state);++j) assert(gui_item(g_state,j)!=OPT_DEM_SPREAD);
                model.dem_mode=DSPMAX_DEM_2X;
            }
        }
        /* DEM Clock & Spread must appear ONLY for TDA1541 / TDA1541A / TDA1540;
         * Shaper must be hidden for SAA7350 (Westlake: sole noise shaper in SAA7350). */
        bool has_dem = false, has_shaper = false;
        unsigned n = gui_count(g_state);
        for (unsigned row = 0; row < n; ++row) {
            g_cursor = row;
            oled_render_menu();
            if (gui_item(g_state, row) == OPT_DEM) {
                has_dem = true;
                assert(strstr(selected_text, "DEM"));
            }
            if (gui_item(g_state, row) == 6u) has_shaper = true;
        }
        assert(has_dem == (id == DP_TDA1541 || id == DP_TDA1541A || id == DP_TDA1540));
        assert(has_shaper == !dac_no_shaper(id));
        if (has_dem) {
            bool spread=false;
            for (unsigned j=0;j<n;++j) spread |= gui_item(g_state,j)==OPT_DEM_SPREAD;
            assert(spread);
        }
        model.dem_mode=DSPMAX_DEM_OFF;
        model.clk_source=DSPMAX_CLK_SRC_INTERNAL;
        status.word_sync_ready=false;
        hold();
        assert(g_state == MENU_STATE_MAIN && g_cursor == 4);
        g_cursor = 3; push();
        assert(g_state == MENU_STATE_DAC && g_cursor == r);
        oled_render_menu();
        assert(selected_text[0] == '*' && strstr(selected_text, dac_profiles[id].name));
    }
    /* Back to Manual (id=0): Filter, OSR, Format/Word/Balanced/DSP bits available in DAC Options */
    unsigned manual_row = 0;
    while (gui_item(MENU_STATE_DAC, manual_row) != DP_MANUAL) ++manual_row;
    g_cursor = manual_row; push();
    assert(model.dac_profile == DP_MANUAL);
    g_cursor = 4; push();
    assert(gui_item(g_state, 0) == OPT_FILTER);
    assert(gui_item(g_state, 1) == OPT_OSR);
    assert(gui_item(g_state, 2) == OPT_DAC_TYPE);
    menu_activate_item(2, true, 0);
    assert(model.output_bits == 18);
}

static void check_tda_osr(void) {
    for (unsigned sync=0;sync<2;sync++) for (unsigned i=0; i<3; ++i) {
        reset();
        model.clk_source=sync ? DSPMAX_CLK_SRC_BCLK : DSPMAX_CLK_SRC_EXT_MCLK;
        model.dac_profile=DP_TDA1541A;
        model.dac_mode=DSPMAX_DAC_TDA1541_SIM_BAL;
        model.sample_rate_hz=48000u<<i;
        model.osr_factor=4u>>i;
        g_cursor=4; push();
        g_cursor=model.osr_factor==1 ? 0 : 1;
        assert(gui_item(g_state,g_cursor)==OPT_OSR);
        push(); cw(); oled_render_menu();
        assert(!strcmp(selected_text, i==0 ? "8x EXP" : i==1 ? "4x EXP" : "2x EXP"));
        hold(); assert(model.osr_factor==(4u>>i));
        push(); cw(); push();
        assert(model.osr_factor==(8u>>i));
        oled_render_menu();
        assert(strstr(selected_text,"EXP"));
        model.osr_factor=4u>>i;
        model.clk_source=DSPMAX_CLK_SRC_INTERNAL;
        assert(osr_offset()==2+i);
        model.clk_source=DSPMAX_CLK_SRC_EXT_MCLK;
        model.dac_profile=DP_TDA1541;
        assert(osr_offset()==2+i);
    }
}

static void check_ext_mclk(void) {
    reset();
    model = (dspmax_runtime_config_t)DSPMAX_RUNTIME_CONFIG_DEFAULT;
    assert(word_sync_menu() && ext_mclk_supported(&model));
    pinout_test=true;
    g_pinout_page=0; oled_render_pinout(); assert(saw_bck);
    model.dac_profile=DP_PCM1702; model.dac_mode=dac_profiles[DP_PCM1702].normal;
    oled_render_pinout(); assert(saw_20);
    model.dac_profile=DP_PCM58; model.dac_mode=dac_profiles[DP_PCM58].normal;
    oled_render_pinout(); assert(saw_18);
    model=(dspmax_runtime_config_t)DSPMAX_RUNTIME_CONFIG_DEFAULT;
    g_pinout_page=1; oled_render_pinout(); assert(saw_wait);
    pinout_test=false;
    model.dac_profile=DP_TDA1541A; model.dac_mode=DSPMAX_DAC_TDA1541_SIM;
    model.clk_source=DSPMAX_CLK_SRC_BCLK; model.dem_mode=DSPMAX_DEM_8X;
    assert(!strcmp(dem_spread_short(DSPMAX_DEM_SPREAD_5PCT),"-10..0%"));
    bool dem=false, bal=false;
    for(unsigned j=0;j<gui_count(MENU_STATE_AUDIO_OPTS);++j) {
        unsigned item=gui_item(MENU_STATE_AUDIO_OPTS,j);
        dem |= item==OPT_DEM;
        bal |= item==OPT_DAC_BALANCED;
    }
    assert(dem && bal && !status.word_sync_ready);
    model=(dspmax_runtime_config_t)DSPMAX_RUNTIME_CONFIG_DEFAULT;
    /* Main menu in ext MCLK mode: [0]=Input(0), [1]=Vol(1), [2]=SigGen(2), [3]=DAC Type(3), [4]=DAC Opts(4), [5]=Clocking(6) */
    assert(g_state==MENU_STATE_MAIN && gui_item(g_state,0)==0 && gui_item(g_state,3)==3 && gui_item(g_state,5)==6);
    g_cursor=5; g_scroll=1; push(); oled_render_menu();
    assert(strstr(selected_text,"ext MCLK"));
    push(); cw(); oled_render_menu(); assert(strstr(selected_text,"BCLK Sync")); push();
    assert(model.clk_source==DSPMAX_CLK_SRC_BCLK && gui_count(g_state)==5);
    assert(!strcmp(clock_warning(),"!BCLK"));
    g_cursor=3; oled_render_menu(); assert(strstr(selected_text,"GP11") && strstr(selected_text,"WAIT"));
    status.word_sync_ready=true; oled_render_menu(); assert(strstr(selected_text,"OK"));
    status.word_sync_ready=false; g_cursor=0; push(); cw(); push();
    assert(model.clk_source==DSPMAX_CLK_SRC_INTERNAL);
    reset();
    /* DAC with MCLK input (SAA7350) does not offer ext MCLK. */
    model.dac_profile=DP_SAA7350;
    model.dac_mode=DSPMAX_DAC_BURRBROWN_20;
    assert(menu_parameter(MENU_STATE_CLOCKING,0).count==1 && gui_item(MENU_STATE_CLOCKING,0)!=0);
    /* PCM1704 only allows normal wiring. */
    model.dac_profile=DP_PCM1704;
    model.dac_mode=DSPMAX_DAC_BURRBROWN_24_BAL;
    assert(menu_parameter(MENU_STATE_CLOCKING,0).count==1 && gui_item(MENU_STATE_CLOCKING,0)!=0);
    model.dac_mode=DSPMAX_DAC_BURRBROWN_24;
    assert(menu_parameter(MENU_STATE_CLOCKING,0).count==3 && gui_item(MENU_STATE_CLOCKING,0)==0);
    for (unsigned j=0;j<gui_count(MENU_STATE_CLOCKING);j++)
        assert(gui_item(MENU_STATE_CLOCKING,j)!=4);
    model.input_source=DSPMAX_INPUT_SPDIF;
    assert(menu_parameter(MENU_STATE_CLOCKING,0).count==1 && gui_item(MENU_STATE_CLOCKING,0)!=0);
    model.input_source=DSPMAX_INPUT_I2S_SLAVE;
    model.clk_source=DSPMAX_CLK_SRC_INTERNAL;
    g_cursor=6; push(); push(); cw(); oled_render_menu();
    assert(strstr(selected_text,"ext MCLK"));
    hold(); assert(model.clk_source==DSPMAX_CLK_SRC_INTERNAL);
    push(); cw(); push();
    assert(model.clk_source==DSPMAX_CLK_SRC_EXT_MCLK && gui_count(g_state)==5);
    status.measured_tcxo_khz=24576;
    for (g_cursor=0;g_cursor<5;g_cursor++) oled_render_menu();
    g_cursor=3; oled_render_menu(); assert(strstr(selected_text,"WAIT"));
    status.word_sync_ready=true; oled_render_menu(); assert(strstr(selected_text,"OK"));
    hold(); assert(g_state==MENU_STATE_MAIN && gui_item(g_state,g_cursor)==6);
    for (g_cursor=0;g_cursor<gui_count(g_state);g_cursor++) oled_render_menu();
    g_cursor=4; push(); assert(g_state==MENU_STATE_AUDIO_OPTS);
    bool saw_osr=false, saw_bal=false;
    for (g_cursor=0;g_cursor<gui_count(g_state);g_cursor++) {
        unsigned id=gui_item(g_state,g_cursor);
        assert(id!=OPT_DAC_BCK);
        if (id==OPT_OSR) saw_osr=true;
        if (id==OPT_DAC_BALANCED) saw_bal=true;
        oled_render_menu();
    }
    assert(saw_osr && !saw_bal);
    status.word_sync_ready=false;
    model.dac_profile=DP_PCM1702;
    model.dac_mode=DSPMAX_DAC_BURRBROWN_20;
    g_cursor=2; oled_render_menu();
    assert(gui_item(g_state,g_cursor)==OPT_DAC_BALANCED && strstr(selected_text,"Bal"));
    push(); cw(); push();
    assert(model.dac_mode==DSPMAX_DAC_BURRBROWN_20_BAL);
    hold(); g_cursor=5; g_scroll=1; push(); push(); ccw(); push();
    assert(model.clk_source==DSPMAX_CLK_SRC_INTERNAL);
    hold(); assert(g_state==MENU_STATE_MAIN && g_cursor==6);
}

int main(void) {
    (void)apply_dac_with_feedback;
    (void)clock_warning;
    check_tda_osr();
    check_ext_mclk();
    reset();
    assert(gui_count(MENU_STATE_VOLUME)==7 && gui_item(MENU_STATE_VOLUME,5)==6);
    model.clk_mode=DSPMAX_CLK_SYNC_SLAVE;
    model.latency_profile=2;
    g_cursor=6; push();
    for (g_cursor=0;g_cursor<gui_count(g_state);++g_cursor) {
        unsigned item=gui_item(g_state,g_cursor);
        assert(item!=2 && item!=3 && item!=7);
        oled_render_menu();
    }
    model.clk_source=DSPMAX_CLK_SRC_EXT_TCXO;
    for (unsigned i=0;i<gui_count(g_state);i++) assert(gui_item(g_state,i)!=7 && gui_item(g_state,i)!=1);
    model.input_source=DSPMAX_INPUT_SIGGEN;
    for (unsigned i=0;i<gui_count(g_state);i++) assert(gui_item(g_state,i)!=2 && gui_item(g_state,i)!=5);
    reset();
    model.osr_factor=1;
    g_cursor=4; push();
    assert(gui_item(g_state,0)==OPT_OSR);
    for (g_cursor=0;g_cursor<gui_count(g_state);++g_cursor) {
        unsigned item=gui_item(g_state,g_cursor);
        assert(item!=OPT_FILTER && item!=6);
        oled_render_menu();
    }
    reset();
    g_siggen_last_wave=SIGGEN_WAVE_WHITE;
    g_cursor=2; push();
    assert(gui_item(g_state,2)==3);
    g_cursor=4; push();
    assert(g_state==MENU_STATE_SIGGEN_PARAMS && option_count(g_state)==5);
    for (unsigned j=0;j<5;j++) {
        assert(k_siggen_presets[gui_item(g_state,j)].kind==1);
        oled_render_menu(); cw();
    }
    hold(); assert(g_cursor==4);
    check_dac();
    const menu_state_t lists[] = { MENU_STATE_INPUT, MENU_STATE_SLEW, MENU_STATE_SIGGEN_PARAMS };
    for (unsigned i=0; i<3; ++i) {
        reset();
        const unsigned parents[] = {0,7,5};
        if (lists[i] == MENU_STATE_SIGGEN_PARAMS) { g_cursor=2; push(); }
        g_cursor=parents[i];
        if (g_cursor >= 5) g_scroll=g_cursor-4;
        oled_render_menu();
        unsigned origin=selected_y;
        push();
        assert(g_state==lists[i]);
        unsigned n = option_count(g_state);
        assert(n+1 == gui_count(g_state));
        g_cursor=0; ccw();
        assert(g_cursor == n-1);
        cw();
        for (unsigned j=0; j<n; ++j) {
            assert(g_cursor == j);
            oled_render_menu();
            assert(selected_y == origin);
            cw();
        }
        assert(g_cursor==0 && !writes);
        hold();
        assert(g_state != lists[i] && !writes);
        oled_render_menu(); assert(selected_y == origin);
    }
    reset();
    assert(model.menu_hold_100ms == 20);
    for (unsigned ticks=3; ticks<=50; ++ticks) check_hold(ticks);
    // Manual has exactly five live clock controls. Source is exercised
    // above on both synchronous inputs. Removed controls must be absent.
    const unsigned counts[] = {0,7,5,0,14,2,5,0,4};
    for (unsigned main=0; main<9; ++main) {
        reset();
        g_cursor = main;
        push();
        menu_state_t page = g_state;
        assert(page != MENU_STATE_MAIN);
        unsigned n = gui_count(page);
        if (page==MENU_STATE_CLOCKING) {
            unsigned ids[]={2,3,4,5,6,8,9};
            assert(n==7);
            for(unsigned k=0;k<n;k++) assert(gui_item(page,k)==ids[k]);
        }
        assert(gui_item(page,n-1) == (page == MENU_STATE_DAC ? (unsigned)DP_COUNT : (unsigned)(menu_item_count(page)-1)));
        if (!counts[main]) {
            assert(g_cursor == current_row(page));
            cw();
            hold();
            assert(!writes && g_state == MENU_STATE_MAIN && g_cursor == main);
            push();
            g_cursor = (g_cursor+1) % (n-1);
            push();
            assert(writes == 1 && g_state == MENU_STATE_MAIN && g_cursor == main);
            continue;
        }
        for (unsigned row=0; row<counts[main]; ++row) {
            reset();
            if (main == 1) model.vol_pot_enabled=true;
            g_cursor = main;
            push();
            g_cursor = row;
            unsigned idx = gui_item(page,row);
            oled_render_menu();
            unsigned origin = selected_y;
            push();
            assert(g_edit.title && g_edit.original == g_edit.value);
            oled_render_menu(); assert(selected_y == origin);
            ccw(); oled_render_menu(); assert(selected_y == origin); g_edit.value = g_edit.original;
            char label[24];
            format_choice(&g_edit,g_edit.value,label,sizeof(label));
            assert(strlen(label) && strlen(label)<18);
            cw(); oled_render_menu(); assert(selected_y == origin); cw(); ccw();
            assert(!writes && g_cursor == row);
            hold();
            assert(!writes && !g_edit.title && g_state == page && g_cursor == row);
            push(); push();
            assert(!writes && !g_edit.title);
            push(); cw();
            float selected = g_edit.value;
            assert(selected != g_edit.original && !writes);
            push();
            unsigned expected_row = row;
            if (page == MENU_STATE_CLOCKING && idx == 6 && model.latency_profile) expected_row--;
            if (page == MENU_STATE_AUDIO_OPTS && idx == OPT_OSR && model.osr_factor==1) expected_row--;
            if (g_cursor != expected_row)
                fprintf(stderr,"page %u item %u row %u expected %u actual %u\n",main,idx,row,expected_row,g_cursor);
            assert(!g_edit.title && g_state == page && g_cursor == expected_row);
            assert(gui_item(page,g_cursor)==idx);
            ui_choice_t after = menu_parameter(page,idx);
            if (after.value != selected)
                fprintf(stderr, "page %u row %u (%s): expected %g, got %g after %u writes\n",
                        main, row, after.title, (double)selected, (double)after.value, writes);
            assert(after.value == selected);
            assert(writes == (after.kind == UI_WAVE ? 0u : 1u));
        }
    }
    reset();
    g_cursor = 6; push(); g_cursor = 1; assert(gui_item(g_state,g_cursor)==3); push(); ccw(); ccw();
    assert(g_edit.value == 1024 && !writes);
    push();
    assert(model.fifo_target_frames == 1024 && writes == 1);
    reset();
    g_cursor = 2; push(); g_cursor = 2; push(); ccw();
    assert(g_edit.value == 950 && !writes);
    cw(); push();
    assert(!writes);
    g_cursor = 5; push(); push();
    assert(g_state == MENU_STATE_SIGGEN && g_cursor == 5 && generator.freq_hz == 20);
    reset();
    g_cursor = 1; push(); push(); cw(); model.volume_step = 30; push();
    assert(model.volume_step == 30 && !writes);
    reset();
    model.input_source = DSPMAX_INPUT_SPDIF;
    g_cursor = 5; push(); push(); cw(); cw();
    assert(g_edit.value == 44100 && !writes);
    hold(); hold(); hold();
    assert(g_state == MENU_STATE_IDLE);
    cw();
    assert(model.volume_step == DSPMAX_VOL_DEFAULT_STEP+1);
    puts("PASS: contextual menu parameters, lists, cancel, confirm, source limits and shortcuts");
}
"""
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp)/"menu"
    for flags in (["-DOLED_WIDTH=128"], ["-DOLED_WIDTH=256", "-DDSPMAX_SSD1322"]):
        subprocess.run(["gcc", "-std=c11", "-O2", "-g", "-Wall", "-Wextra", "-Werror",
                        "-fsanitize=undefined", "-fno-sanitize-recover=all", "-Itests/stubs",
                        "-Isrc", *flags, "-x", "c", "-", "-o", exe], input=stub, text=True, check=True)
        subprocess.run([exe], check=True)
