# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
"""Exercise volume curves and delayed Core 1 decoder ownership on the host."""
from pathlib import Path
import subprocess
import tempfile

source = Path("src/audio_engine.c").read_text()


def section(start, end):
    i = source.index(start)
    return source[i:source.index(end, i)]


def function(start):
    return section(start, "\n}") + "\n}\n"


code = r"""
#include <assert.h>
#include <limits.h>
#include <math.h>
#include "rt02.h"
#include "dspmax_config.h"
#define __not_in_flash_func(x) x
static dspmax_runtime_config_t g_cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
static rt02_job_t g_right_job;
static bool g_reset_right_hdcd;
static struct { int hdcd; } g_ch_left, g_ch_right;
static unsigned depth;
static unsigned save_and_disable_interrupts(void) { return depth++; }
static void restore_interrupts(unsigned n) { assert(--depth == n); }

static void check_access(int *state) {
    assert(state != &g_ch_right.hdcd || !rt02_pending(&g_right_job));
}
static void hdcd_channel_init(int *state) { check_access(state); *state=0; }
static uint8_t hdcd_get_gain_steps(int *state) { check_access(state); return *state; }
#define hdcd_is_active(s) (hdcd_get_gain_steps(s)>0)
#define hdcd_is_pe_active(s) (hdcd_get_gain_steps(s)>0)
#define dac_copy_silence(...) ((void)0)
static void next_block(void) {
"""
code += section("    if (rt02_pending(&g_right_job)) {", "    if (g_reset_right) {")
code += r"""
}
static void check_status(int expected) {
    struct { bool hdcd_active, hdcd_pe_active; int hdcd_gain_steps; } st, *out_status=&st;
"""
code += section("    const bool right_valid =", "    out_status->spdif_pre_emphasis")
code += section("        const uint8_t gl = hdcd_get_gain_steps", "    }\n    restore_interrupts")
code += r"""
    assert(st.hdcd_gain_steps==expected && st.hdcd_active==(expected>0) &&
           st.hdcd_pe_active==(expected>0));
}
"""
code += section("typedef struct {\n    int32_t gain[", "static int32_t g_iso_headroom_q31")
code += function("static void init_volume_table(")
code += function("void audio_engine_set_vol_curve(")
code += function("void audio_engine_set_hdcd_mode(")
code += r"""
int main(void) {
    for (unsigned c=0; c<=DSPMAX_VOL_CURVE_LIN; ++c) {
        init_volume_table(c);
        audio_engine_set_vol_curve(c);
        const volume_table_t *t=&g_volume[g_cfg.vol_curve];
        assert(g_cfg.vol_curve==c && !depth);
        assert(t->gain[0]==0 && t->db[0]==-120.0f);
        for (unsigned i=1;i<=DSPMAX_VOL_STEPS_MAX;i++) {
            double u=(double)i/DSPMAX_VOL_STEPS_MAX, v=1.0-u;
            double db=c==DSPMAX_VOL_CURVE_LIN ? 20*log10(u) :
                      c==DSPMAX_VOL_CURVE_LOG ? DSPMAX_VOL_MIN_DB*v :
                      -60*pow(v,1.45)-18*pow(v,6.0);
            double gain=c==DSPMAX_VOL_CURVE_LIN ? u : pow(10.0,db/20);
            assert(t->gain[i]==(int32_t)(gain*INT32_MAX) && t->db[i]==(float)db);
            assert(t->gain[i]>t->gain[i-1]);
        }
    }
    audio_engine_set_vol_curve((dspmax_vol_curve_t)255);
    assert(g_cfg.vol_curve==DSPMAX_VOL_CURVE_PERC);
    g_ch_right.hdcd=9;
    check_status(9);
    rt02_publish(&g_right_job,true);
    check_status(0);
    audio_engine_set_hdcd_mode(DSPMAX_HDCD_OFF);
    next_block();
    assert(g_reset_right_hdcd && g_ch_right.hdcd==9);
    rt02_publish(&g_right_job,false);
    check_status(0);
    audio_engine_set_hdcd_mode(DSPMAX_HDCD_AUTO);
    next_block();
    assert(!g_reset_right_hdcd && !g_ch_right.hdcd && !depth);
    g_ch_right.hdcd=7;
    check_status(7);
}
"""
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp)/"audio_state"
    subprocess.run(["gcc", "-std=c11", "-O2", "-g", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=undefined", "-fno-sanitize-recover=all", "-Itests/stubs",
                    "-Isrc", "-x", "c", "-", "-lm", "-o", exe], input=code, text=True, check=True)
    subprocess.run([exe], check=True)
print("PASS: 303 volume entries and delayed HDCD worker")
