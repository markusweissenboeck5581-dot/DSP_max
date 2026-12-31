# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
"""Run the actual input switch, relay guard and crossfeed with a simulated clock."""
from pathlib import Path
import tempfile
import subprocess

source = Path("src/audio_engine.c").read_text()


def section(start, end):
    i = source.index(start)
    return source[i:source.index(end, i)]


def function(start):
    return section(start, "\n}") + "\n}\n"


stub = r"""
#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <limits.h>
#include "york_sync.h"
static unsigned g_osr_target=16, g_saved_target;
static bool g_resume_i2s;
static dspmax_runtime_config_t g_saved_i2s;
static dspmax_input_source_t g_before_generator;
static dspmax_clk_source_t g_preferred_sync;
static ext_mclk_sync_t g_ext_mclk;
#define __not_in_flash_func(x) x
#define SIGGEN_WAVE_OFF 0
#define SIGGEN_WAVE_SINE 1
typedef int siggen_wave_t;
static struct { struct { int wave; } cfg; } g_siggen;
static dspmax_runtime_config_t g_cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
#include "tx_guard.h"
static struct { tx_guard_t guard; } g_audio_dma;
static bool g_relay_on, g_sig_ok_prev, g_reset_input, g_reset_right, g_rx_locked;
static bool g_flash_busy, g_muted, g_auto_muted, enabled, pin;
static unsigned g_detected_fs_hz, g_pending_fs_hz, g_pending_fs_streak;
static unsigned g_vcxo_frame_acc, g_sig_ok_since, now, depth;
static int32_t g_xfeed_lp_l, g_xfeed_lp_r;
#define gpio_put(p, b) (pin = (b))
#define event_log_push(a,b,c) ((void)0)
#define make_timeout_time_ms(ms) (now + (ms))
#define time_reached(t) (now >= (t))
#define siggen_set_wave(s,w) ((s)->cfg.wave = (w))
#define dspmax_filter_set_deemph_state(x,y) ((void)0)
#define dspmax_channel_reset_shaper(x) ((void)0)
#define audio_dma_rx_reset_read_ptr(x) ((void)0)
#define soft_vcxo_reset(x) ((void)0)
#define spdif_rx_flush() ((void)0)
static void spdif_rx_set_enabled(bool on) { assert(!pin && depth); enabled = on; }
static unsigned save_and_disable_interrupts(void) { return depth++; }
static void restore_interrupts(unsigned n) { assert(--depth == n); }
#define sleep_ms(ms) assert(!depth)
#define tcxo_gpin_finish() 0
#define audio_dma_stop_tx(dma) assert(!depth)
static void apply_dac_and_dma_reconfig_stopped(bool change) {
    assert(change && !depth);
    gp20_normalize(&g_cfg);
}
"""
stub += function("static bool word_sync_selected(")
stub += section("static bool dac_mode_supports_16x", "static audio_plan_t g_plan;")
stub += function("static void __not_in_flash_func(relay_drop)")
stub += function("void audio_engine_set_clk_source(")
stub += function("void audio_engine_set_input(")
stub += function("void audio_engine_set_siggen_wave(")
stub += section("#define RELAY_RELEASE_DELAY_MS", "\n") + "\n"
stub += "static void supervise(void) {\n"
stub += section("    const bool siggen_on = (g_cfg.input_source", "    /* 1. FIFO-Fehler")
stub += function("    /* 3. Relais:")
stub += r"""
int main(void) {
    g_cfg.clk_source = DSPMAX_CLK_SRC_INTERNAL; // Exercise the fallback's input selector.
    for (unsigned i=0; i<100; ++i) {
        audio_engine_set_input(DSPMAX_INPUT_SPDIF);
        assert(enabled && !pin && !g_rx_locked);
        supervise();
        now += 500;
        supervise();
        assert(!pin);
        g_rx_locked = true;
        supervise();
        now += RELAY_RELEASE_DELAY_MS-1;
        supervise();
        assert(!pin);
        ++now;
        g_audio_dma.guard.fault = TX_NO_PROGRESS;
        supervise();
        assert(!pin);
        g_audio_dma.guard.fault = TX_OK;
        supervise();
        assert(pin);
        g_rx_locked = false;
        supervise();
        assert(!pin);
        audio_engine_set_siggen_wave(SIGGEN_WAVE_SINE);
        assert(!enabled && !pin);
        audio_engine_set_siggen_wave(SIGGEN_WAVE_OFF);
        assert(g_cfg.input_source == DSPMAX_INPUT_SPDIF && enabled && !depth);
        audio_engine_set_input(DSPMAX_INPUT_I2S_SLAVE);
        assert(g_cfg.input_source == DSPMAX_INPUT_I2S_SLAVE && !enabled && !depth);
        assert(g_cfg.clk_source==DSPMAX_CLK_SRC_INTERNAL);
        g_rx_locked = true;
        g_muted = true;
        supervise();
        now += 500;
        supervise();
        assert(!pin);
        g_muted = false;
    }
    g_cfg.clk_source = DSPMAX_CLK_SRC_EXT_MCLK;
    audio_engine_set_input(DSPMAX_INPUT_SPDIF);
    assert(g_cfg.input_source == DSPMAX_INPUT_SPDIF && g_cfg.clk_source == DSPMAX_CLK_SRC_INTERNAL && enabled && !depth);
    audio_engine_set_input(DSPMAX_INPUT_I2S_SLAVE);
    assert(g_cfg.input_source == DSPMAX_INPUT_I2S_SLAVE && g_cfg.clk_source == DSPMAX_CLK_SRC_EXT_MCLK && !enabled && !depth);
    audio_engine_set_siggen_wave(SIGGEN_WAVE_SINE);
    assert(g_cfg.input_source == DSPMAX_INPUT_SIGGEN && g_cfg.clk_source == DSPMAX_CLK_SRC_INTERNAL && !enabled && !depth);
    audio_engine_set_siggen_wave(SIGGEN_WAVE_OFF);
    assert(g_cfg.clk_source==DSPMAX_CLK_SRC_EXT_MCLK);
    g_cfg.dac_profile=DP_TDA1541A;
    g_cfg.dac_mode=DSPMAX_DAC_TDA1541_SIM_BAL;
    g_cfg.dem_mode=DSPMAX_DEM_4X;
    g_cfg.dem_spread=DSPMAX_DEM_SPREAD_3PCT;
    g_cfg.osr_factor=g_osr_target=8;
    audio_engine_set_clk_source(DSPMAX_CLK_SRC_BCLK);
    for(unsigned n=0;n<3;n++) {
        audio_engine_set_siggen_wave(SIGGEN_WAVE_SINE);
        assert(g_cfg.dac_mode==DSPMAX_DAC_TDA1541_SIM && !g_cfg.dem_mode && g_cfg.osr_factor==4);
        audio_engine_set_siggen_wave(SIGGEN_WAVE_OFF);
        assert(g_cfg.clk_source==DSPMAX_CLK_SRC_BCLK && g_cfg.dac_mode==DSPMAX_DAC_TDA1541_SIM_BAL);
        assert(g_cfg.osr_factor==8 && g_cfg.dem_mode==DSPMAX_DEM_4X && g_cfg.dem_spread==DSPMAX_DEM_SPREAD_3PCT);
    }
    dspmax_runtime_config_t block_cfg = g_cfg;
    block_cfg.crossfeed = true;
    unsigned frames = 2;
    int32_t in_left_blk[] = {INT32_MIN, INT32_MAX};
    int32_t g_in_right_blk[] = {INT32_MAX, INT32_MIN};
    g_xfeed_lp_l = INT32_MAX;
    g_xfeed_lp_r = INT32_MIN;
"""
stub += section("    if (block_cfg.crossfeed)", "    /* Echtzeit-Spitzenpegel")
stub += "assert(in_left_blk[0] < 0 && g_in_right_blk[0] > 0);\n}\n"
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp)/"controls"
    subprocess.run(["gcc", "-std=c11", "-O2", "-g", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=undefined", "-fno-sanitize-recover=all", "-Itests/stubs",
                    "-Isrc", "-x", "c", "-", "-o", exe], input=stub, text=True, check=True)
    subprocess.run([exe], check=True)
print("PASS: 100 source changes, relay delay, mute and full-scale crossfeed")
