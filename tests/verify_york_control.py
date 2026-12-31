# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
"""Run the production polling and PIO start paths with a simulated GP20 and RX DMA."""
from pathlib import Path
import subprocess
import tempfile

engine = Path("src/audio_engine.c").read_text()


def function(name):
    start = engine.index("static void " + name + "(")
    return engine[start:engine.index("\n}", start)+2] + "\n"


code = r"""
#include <assert.h>
#include "york_sync.h"
#include "tx_guard.h"
static ext_mclk_sync_t g_ext_mclk;
static dspmax_runtime_config_t g_cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
static struct { tx_guard_t guard; } g_audio_dma;
static struct { uint32_t timerawl; } timer, *timer_hw = &timer;
static unsigned khz, frames, starts, resets, stops, depth, checks;
static bool dropped, pending, g_hw_mclk_active;
static unsigned core, changes, paused, resumed, g_pending_fs_streak, g_no_lrclk_polls;
static uint32_t g_drift_trips;
static bool g_reset_input;
enum { g_sm_i2s_in=0, g_sm_lrclk_meas=1, g_rx_pio=0, g_dac_pio=1, g_aux_pio=2 };
#define clock_get_hz(c) core
#define tight_loop_contents() do { assert(pending); pending=false; } while(0)
#define pio_set_sm_mask_enabled(p,m,on) do { assert(!pending && !(on) && (m)==((p)==g_dac_pio ? 15u : (p)==g_aux_pio ? 2u : 3u)); paused|=1u<<(p); } while(0)
void board_switch_audio_pll(uint32_t hz) {
    assert(paused==7 && core!=hz);
    core=hz; ++changes; paused=0; resumed=0;
}
#define i2s_slave_in_program_init(...) (resumed=1)
#define lrclk_measure_program_init(...) do { assert(resumed==1); resumed=2; } while(0)
#define audio_dma_restart_rx(p) do { assert(resumed==2); resumed=3; } while(0)
#define pio_sm_set_enabled(p,sm,on) do { assert((on) && resumed>=3); ++resumed; } while(0)
enum { g_sm_mclk=1, g_sm_dac=0, g_sm_dac_inv=1, g_sm_ext_mclk=2, g_sm_dem=3 };
#define word_sync_selected() word_sync_source(g_cfg.clk_source)
#define rt02_pending(p) pending
static uint32_t tcxo_gpin_finish(void) { return khz; }
#define tcxo_gpin_start() (++checks)
static uint32_t audio_dma_rx_producer(const void *p) {
    assert(p==&g_audio_dma && depth==1);
    return frames;
}
#define audio_dma_rx_reset_read_ptr(p) (++resets)
#define audio_dma_wait_tx_ready(p) (resets==starts+1)
#define dac_mode_uses_inv_sm(m) ((m)!=DSPMAX_DAC_BURRBROWN_24)
#define save_and_disable_interrupts() (depth++)
#define restore_interrupts(n) assert(--depth==(n))
#define relay_drop() (dropped=true)
#define audio_dma_stop_tx(p) do { assert(dropped); ++stops; } while(0)
#define pio_enable_sm_multi_mask_in_sync(p,a,b,c) do { \
    assert(depth==1 && !(a) && (b)==13u && !(c) && g_ext_mclk.ready); ++starts; \
} while(0)
static void apply_dac_and_dma_reconfig_stopped(bool change) {
    assert(!change && dropped && stops==starts);
    g_ext_mclk=(ext_mclk_sync_t){0};
    dropped=false;
}
"""
code += function("switch_audio_family_stopped")
code += function("enable_all_pios_in_sync") + function("word_sync_poll")
code += r"""
static void tick(unsigned rate) {
    timer.timerawl += 20000;
    frames += g_cfg.sample_rate_hz / 50;
    word_sync_poll(rate);
    assert(!depth);
}
int main(void) {
    core=512000000; pending=true;
    switch_audio_family_stopped(DSPMAX_CLK_FAMILY_44K);
    assert(core==508000000 && resumed==5 && changes==1 && g_reset_input);
    switch_audio_family_stopped(DSPMAX_CLK_FAMILY_44K);
    assert(!paused && changes==1);
    switch_audio_family_stopped(DSPMAX_CLK_FAMILY_48K);
    assert(core==480000000 && resumed==5 && changes==2);
    g_cfg.clk_source=DSPMAX_CLK_SRC_INTERNAL;
    switch_audio_family_stopped(DSPMAX_CLK_FAMILY_48K);
    assert(core==512000000 && resumed==5 && changes==3);
    core=DSPMAX_FB_SYS_CLOCK_HZ;
    g_cfg.clk_source=DSPMAX_CLK_SRC_EXT_MCLK;
    switch_audio_family_stopped(DSPMAX_CLK_FAMILY_44K);
    assert(!paused && core==DSPMAX_FB_SYS_CLOCK_HZ && changes==3);
    g_cfg.clk_source=DSPMAX_CLK_SRC_EXT_MCLK;
    g_cfg.dac_mode=DSPMAX_DAC_BURRBROWN_24;
    g_cfg.sample_rate_hz=48000;
    g_cfg.osr_factor=16;
    g_cfg.mclk_out_enabled=true;
    g_cfg.dem_mode=DSPMAX_DEM_8X;
    enable_all_pios_in_sync(g_cfg.dac_mode);
    khz=22579;
    for (unsigned i=0;i<30;i++) tick(48000);
    assert(!starts && !resets && !stops);
    for (unsigned n=1;n<=3;n++) {
        khz=24576;
        for (unsigned j=0;j<10;j++) tick(48000);
        assert(!g_ext_mclk.ready && starts==n-1);
        tick(48000);
        assert(g_ext_mclk.ready && starts==n && resets==n);
        tick(48000);
        assert(starts==n);
        khz=n==1 ? 0 : n==2 ? 22579 : 24576;
        tick(n==3 ? 0 : 48000);
        assert(!g_ext_mclk.ready && stops==n);
    }
    const unsigned rates[]={44100,48000,88200,96000,176400,192000};
    for (unsigned i=0;i<6;i++) {
        unsigned fs=rates[i];
        g_cfg.sample_rate_hz=fs;
        g_cfg.osr_factor=16u>>(i/2);
        khz=i%2 ? 24576 : 22579;
        unsigned since=timer.timerawl;
        for (unsigned j=0;j<50 && !g_ext_mclk.ready;j++) tick(fs);
        assert(g_ext_mclk.ready && starts==4+i && timer.timerawl-since==220000);
        khz=0;
        tick(fs);
        assert(!g_ext_mclk.ready && stops==4+i);
    }
    unsigned before=checks;
    pending=true;
    tick(48000);
    pending=false;
    g_audio_dma.guard.fault=TX_NO_PROGRESS;
    for (unsigned j=0;j<20;j++) tick(48000);
    assert(checks==before && starts==9 && !g_ext_mclk.ready);
    g_audio_dma.guard.fault=TX_OK;
    g_cfg.clk_source=DSPMAX_CLK_SRC_BCLK;
    khz=0;
    for (unsigned i=0;i<6;i++) {
        unsigned fs=rates[i];
        g_cfg.sample_rate_hz=fs;
        g_cfg.osr_factor=16u>>(i/2);
        unsigned since=timer.timerawl;
        for(unsigned j=0;j<20 && !g_ext_mclk.ready;j++) tick(fs);
        assert(g_ext_mclk.ready && starts==10+i && timer.timerawl-since==220000);
        assert(checks==before);
        tick(0);
        assert(!g_ext_mclk.ready && stops==10+i);
    }
    for(unsigned j=0;j<11;j++) tick(192000);
    assert(starts==16 && g_ext_mclk.ready && !g_drift_trips);
    assert(!sync_drift(&g_ext_mclk,64));
    for(unsigned j=0;j<4;j++) sync_drift(&g_ext_mclk,78);
    tick(192000);
    assert(g_drift_trips==1 && stops==16 && !g_ext_mclk.ready);
    for(unsigned j=0;j<11;j++) tick(192000);
    assert(starts==17 && g_ext_mclk.ready && !g_ext_mclk.drift);
}
"""
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp)/"york"
    subprocess.run(["gcc", "-std=c11", "-O2", "-g", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=undefined", "-fno-sanitize-recover=all", "-Itests/stubs",
                    "-Isrc", "-x", "c", "-", "-o", exe], input=code, text=True, check=True)
    subprocess.run([exe], check=True)
print("PASS: York start, clock loss, family mismatch, missing LRCLK and fault interlock")
