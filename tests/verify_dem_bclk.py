# SPDX-FileCopyrightText: 2026 Markus Weissenb?ck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
"""Exercise production BCLK patterns and verify the corresponding PIO edge loop."""
from pathlib import Path
import subprocess
import tempfile

pio = Path("pio/dem_clk_out.pio").read_text()
ops = [s.strip() for s in pio.split("% c-sdk")[0].splitlines()
       if s.startswith("    ")]
assert ops == ["pull noblock", "mov x, osr", "out y, 5", "wait 0 gpio 11",
               "wait 1 gpio 11", "jmp y-- pulse", "mov pins, ~isr",
               "mov isr, ~isr", "jmp !osre half"]
assert "sm_config_set_out_shift(&c, true, false, 30)" in pio
assert "sm_config_set_out_pins(&c, pin, 2)" in pio
engine = Path("src/audio_engine.c").read_text()
start = engine.index("static uint32_t __not_in_flash_func(dem_pattern)")
code = """
#include "york_sync.h"
#include <assert.h>
#define __not_in_flash_func(x) x
static float g_dem_residual;
""" + engine[start:engine.index("\n}",start)+2] + """
int main(void) {
    unsigned rates[]={44100,48000,88200,96000,176400,192000};
    for(unsigned i=0;i<6;i++) for(unsigned ratio=2;ratio<=8;ratio+=2) {
        unsigned fs=rates[i], nominal=ratio*fs;
        unsigned max=2u*dem_max_mode(fs);
        assert(max==(i<2 ? 8u : i<4 ? 4u : 2u));
        if(ratio>max) nominal=max*fs;
        for(int pct=-10;pct<=5;pct++) {
            float hz=nominal*(100+(ratio>=max && pct>0 ? -pct : pct))/100.0f;
            assert(hz<=384000);
            g_dem_residual=0;
            unsigned sum=0;
            for(unsigned n=0;n<128;n++) {
                uint32_t word=dem_pattern(fs,hz);
                unsigned high=0,low=0;
                for(unsigned j=0;j<6;j++,word>>=5) {
                    unsigned count=(word&31)+1;
                    assert(count>=4 && count<=18);
                    if(j%2) high+=count; else low+=count;
                }
                assert(!word);
                if(!pct) assert(high==low);
                sum+=high+low;
            }
            double err=128.0*192*fs/hz-sum;
            assert(err > -0.01 && err < 1.01);
        }
    }
}
"""
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp)/"dem"
    subprocess.run(["gcc","-std=c11","-O2","-g","-Wall","-Wextra","-Werror",
                    "-fsanitize=undefined","-fno-sanitize-recover=all","-Isrc","-Itests/stubs","-x","c","-","-o",exe],
                   input=code,text=True,check=True)
    subprocess.run([exe],check=True)
print("PASS: DEM BCLK edge counts, 6 rates, 4 ratios and spread")
