# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
"""Verify live, decay and peak luminance in the SSD1322 framebuffer."""
from pathlib import Path
import subprocess
import tempfile

ui = Path("src/ui_menu.c").read_text(encoding="utf-8")
code = r"""
#include <assert.h>
#include "oled.c"
#include "spectrum.h"

static oled_t panel;
static oled_t *g_oled = &panel;
static unsigned g_oled_eff_brightness;
"""
for name in ("uint8_t wide_gray_label", "uint8_t wide_gray_mid",
             "uint8_t wide_gray_subtle", "void wide_spectrum_draw_ch"):
    start = ui.index("static " + name + "(")
    code += ui[start:ui.index("\n}", start)+2] + "\n"

code += r"""
static void check(unsigned base) {
    float live[SPEC_BARS] = {0}, bar[SPEC_BARS] = {0}, pk[SPEC_BARS] = {0};
    uint32_t hold[SPEC_BARS] = {0};
    const unsigned levels[] = {20, 5, 0, 0, 18, 0, 0};
    const unsigned times[] = {100, 200, 300, 800, 900, 1000, 4000};
    const unsigned tails[] = {20, 15, 10, 5, 18, 13, 0};
    const unsigned peaks[] = {20, 20, 20, 18, 18, 18, 0};
    assert(wide_gray_subtle() < wide_gray_label());
    assert(wide_gray_label() < wide_gray_mid() && wide_gray_mid() < 15);
    for (unsigned i=0; i<sizeof(levels)/sizeof(levels[0]); ++i) {
        oled_clear(&panel);
        live[0] = live[SPEC_BARS-1] = levels[i]/20.0f;
        wide_spectrum_draw_ch(base, 20, bar, pk, hold, live, times[i],
                              i==6 ? 1.f : .25f, i==6 ? 1.f : .1f);
        for (unsigned b=0; b<SPEC_BARS; ++b) {
            bool signal = b==0 || b==SPEC_BARS-1;
            for (unsigned y=0; y<20; ++y) {
                unsigned expected = y==0 ? wide_gray_subtle() : 0;
                if (signal && y<levels[i]) expected=15;
                else if (signal && y+1==peaks[i]) expected=wide_gray_mid();
                else if (signal && y<tails[i]) expected=wide_gray_label();
                unsigned idx = ((base-y)*OLED_WIDTH + 137+2*b)/2;
                assert(panel.fb[idx] == expected); // odd x, adjacent pixel stays dark
            }
        }
    }
}

int main(void) {
    for (unsigned pct=5; pct<=100; pct+=5) {
        g_oled_eff_brightness=pct;
        check(34);
        check(56);
    }
}
"""
with tempfile.TemporaryDirectory() as tmp:
    hw = Path(tmp)/"hardware"
    hw.mkdir()
    (hw/"i2c.h").write_text("typedef void i2c_inst_t;\n")
    exe = Path(tmp)/"spectrum_display"
    subprocess.run(["gcc", "-std=c11", "-O2", "-g", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=undefined", "-fno-sanitize-recover=all", "-Isrc",
                    "-I"+tmp, "-DDSPMAX_SSD1322=1", "-x", "c", "-", "-o", exe],
                   input=code, text=True, check=True)
    subprocess.run([exe], check=True)
