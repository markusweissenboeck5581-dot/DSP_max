# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
"""Exercise the UI headers with real framebuffers, a fake ADC and a fake clock."""
from pathlib import Path
import subprocess
import tempfile

ui = Path("src/ui_menu.c").read_text(encoding="utf-8")


def function(signature):
    start = ui.index(signature)
    return ui[start:ui.index("\n}", start)+2] + "\n"


code = r"""
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "oled.c"

typedef unsigned uint;
static oled_t panel, reference;
static oled_t *g_oled = &panel;
static bool configured, ready;
static bool bclk;
#define clock_warning() (bclk ? "!BCLK" : "!MCLK")
#define word_sync_menu() configured
#define audio_engine_sync_ready() ready
static unsigned channel = 2, reads, now, raw;
enum { ADC_TEMPERATURE_CHANNEL_NUM = 4 };
static uint adc_get_selected_input(void) { return channel; }
static void adc_select_input(uint ch) { channel = ch; }
static uint adc_read(void) { ++reads; return channel == 4 ? raw : 0; }
static void adc_set_temp_sensor_enabled(bool on) { assert(on); }
#define to_ms_since_boot(t) now
static void format_vol_header(char *dst, size_t n) { snprintf(dst, n, "-99.9dB"); }
"""
code += function("static float read_cpu_temp_c")
code += function("static void draw_header_temp")
code += "#ifdef DSPMAX_SSD1322\n"
code += r"""
#define event_log_has_alert() true
#define wide_gray_mid() 10
#define wide_gray_subtle() 4
#define audio_engine_get_volume_step() 100
"""
code += function("static void wide_meter") + function("static void wide_header")
code += "#else\n" + function("static void compact_header") + "#endif\n"
code += r"""
static void check(int c, const char *digits) {
    now += 6000;
    raw = (unsigned)lround((0.706 + (27-c)*0.001721)*4096/3.3);
    unsigned before = reads;
    oled_clear(&panel);
    oled_clear(&reference);
#ifdef DSPMAX_SSD1322
    wide_header("Signal Generator", "18/18");
    unsigned x = 140, y = 2;
    bool inv = false;
#else
    compact_header("Generator", true);
    unsigned x = 58, y = 1;
    bool inv = true;
#endif
    assert(channel == 2 && reads == before + 18);
    now += 499;
    (void)read_cpu_temp_c();
    assert(reads == before + 18);
    oled_draw_str(&reference, x, y, digits, inv);
    oled_draw_str(&reference, x+18, y, "C", inv);
    for (unsigned row=0; row<8; ++row) {
        for (unsigned col=0; col<6; ++col) {
            bool ring = (row==0 || row==3) ? (col==1 || col==2)
                      : (row==1 || row==2) && (col==0 || col==3);
            oled_set_pixel(&reference, x+12+col, y+row, ring != inv);
        }
    }
    for (unsigned row=0; row<8; ++row)
        for (unsigned col=x; col<x+24; ++col) {
#ifdef DSPMAX_SSD1322
            unsigned i = ((y+row)*OLED_WIDTH+col)/2;
            assert(panel.fb[i] == reference.fb[i]);
#else
            unsigned i = ((y+row)/8)*OLED_WIDTH+col;
            assert(((panel.fb[i]^reference.fb[i]) & (1u<<((y+row)%8))) == 0);
#endif
        }
}

int main(void) {
    check(7, "07");
    check(42, "42");
    check(99, "99");
    check(105, "HI");
    check(-4, "LO");
    configured=true;
    for (unsigned src=0;src<2;src++) for (unsigned i=0;i<2;i++) {
        bclk=src;
        ready=i;
        oled_clear(&panel);
        oled_clear(&reference);
#ifdef DSPMAX_SSD1322
        wide_header("Clocking","1/5");
        oled_text(&reference,100,2,ready ? "1/5" : (src ? "!BCLK" : "!MCLK"),ready ? 10 : 15,0);
        for(unsigned y=2;y<10;y++) for(unsigned x=100;x<130;x+=2)
            assert(panel.fb[(y*OLED_WIDTH+x)/2]==reference.fb[(y*OLED_WIDTH+x)/2]);
#else
        compact_header("Clocking",true);
        oled_fill_rect(&reference,0,0,OLED_WIDTH,10,true);
        oled_draw_str(&reference,84,1,ready ? "-99.9dB" : (src ? "!BCLK" : "!MCLK"),true);
        for(unsigned x=84;x<128;x++) {
            assert(panel.fb[x]==reference.fb[x]);
            assert(panel.fb[x+128]==reference.fb[x+128]);
        }
#endif
    }
}
"""
with tempfile.TemporaryDirectory() as tmp:
    hw = Path(tmp)/"hardware"
    hw.mkdir()
    (hw/"i2c.h").write_text("typedef void i2c_inst_t;\n")
    for flags in ([], ["-DDSPMAX_SSD1322=1"]):
        exe = Path(tmp)/"temperature"
        subprocess.run(["gcc", "-std=c11", "-O2", "-g", "-Wall", "-Wextra", "-Werror",
                        "-fsanitize=undefined", "-fno-sanitize-recover=all", "-Isrc",
                        "-I"+tmp, *flags, "-x", "c", "-", "-lm", "-o", exe],
                       input=code, text=True, check=True)
        subprocess.run([exe], check=True)
print("PASS: temperature digits, degree symbol, ADC restore and cache on both OLEDs")
