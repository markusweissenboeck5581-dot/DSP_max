# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
"""Run the actual timing selection and PIO patch code, then trace both buses."""
from pathlib import Path
import re
import subprocess
import tempfile

source = Path("pio/dac_out_burst.pio").read_text() + "\n" + Path("pio/dac_out_slow.pio").read_text()
engine = Path("src/audio_engine.c").read_text()
assert "configure_dac_polarity(inverse_pins)" in engine
assert "if (!burst && !ext_mclk_use_fast_pcm1704(&g_cfg))" in engine
assert "sm_config_set_out_pins(&c, 16, balanced ? 4 : 2)" in source
assert "sm_config_set_in_shift(&c, false, false, 32)" in source
assert "sm_config_set_out_shift(&c, false, true, 32)" in source
assert "sm_config_set_clkdiv(&c, 1.0f)" in source

programs = {}
code = r"""
#include "york_sync.h"
#include <stdio.h>
#include <assert.h>
typedef unsigned uint;
static dspmax_runtime_config_t g_cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
struct ram { uint16_t instr_mem[32]; };
#define panic(msg) assert(0)
"""
for name in ("pcm_burst", "sim_burst", "pcm_slow"):
    body = source.split(".program " + name)[1].split(".wrap\n")[0]
    ops, labels, fields = [], {}, []
    for line in body.splitlines():
        line = line.partition(";")[0].strip()
        if line.endswith(":"):
            label = line.split()[-1][:-1]
            labels[label] = len(ops)
            if line.startswith("public "):
                code += f"#define {name}_offset_{label} {len(ops)}\n"
        elif line and not line.startswith("."):
            op, side, delay = re.fullmatch(r"(.*?)\s+side (\d)(?: \[(\d)\])?", line).groups()
            ops.append((op, int(side)))
            # The initializer patches only SET immediates and delays.
            imm = int(op.split()[-1]) if op.startswith("set ") else 0
            fields.append(imm | (int(delay or 0) << 8))
    assert len(ops) + 7 + (9 if name=="sim_burst" else 0) <= 32
    if name!="pcm_slow": assert len(ops) + 5 + 9 <= 32
    programs[name] = ops, labels
    code += f"static const uint16_t {name}_program_instructions[]={{" + ",".join(map(str, fields)) + "};\n"

code += engine[engine.index("static bool dac_mode_uses_inverse_pins"):engine.index("static uint8_t dac_mode_default_bits")]
code += engine[engine.index("static bool dac_mode_supports_16x"):engine.index("static audio_plan_t g_plan;")]
code += source[source.index("static inline uint16_t burst_loop_count"):source.index("static inline void dac_burst_program_init")]
code += "static void patch(struct ram *pio,uint offset,bool sim,bool slow,bool ad,uint bits,uint period) {\n"
code += source[source.index("    const uint half = period"):source.index("    sm_config_set_out_pins")]
code += r"""
}
int main(void) {
    unsigned rates[]={44100,48000,88200,96000,176400,192000};
    unsigned sys[]={307200000,381000000,404000000,408000000,424000000,432000000,480000000,508000000,512000000};
    for (unsigned id=1; id<DP_COUNT; ++id) {
        const dac_format_t *f=dac_format_for(dac_profiles[id].normal);
        g_cfg.dac_profile=id;
        for (unsigned bal=0; bal<2; ++bal) {
            g_cfg.dac_mode=bal ? f->balanced : f->normal;
            if (!dac_profile_matches(id,g_cfg.dac_mode)) continue;
            for (unsigned i=0;i<6;i++) {
                unsigned fs=rates[i];
                g_cfg.sample_rate_hz=fs;
                unsigned normal=dac_limit_osr(id,fs,16);
                unsigned max=normal;
                if (id==DP_TDA1541A || id==DP_TDA1541) {
                    max=audio_engine_max_osr_for(g_cfg.dac_mode,fs);
                    assert(normal==(4u>>(i/2)));
                    assert(max==(id==DP_TDA1541A ? normal*2 : normal));
                    assert(automatic_osr_limit(false)==normal);
                    assert(automatic_osr_limit(true)==max);
                }
                for (unsigned osr=max; osr; osr>>=1) {
                    g_cfg.osr_factor=osr;
                    bool ad=dac_ad_latch(id), slow=id==DP_PCM56 || id==DP_PCM1700;
                    bool sim=id==DP_TDA1541 || id==DP_TDA1541A || id==DP_TDA1540;
                    bool expected=sim || slow || ad || id==DP_PCM1702 || id==DP_PCM58 || id==DP_PCM61 ||
                        id==DP_PCM63 || (id==DP_PCM1704 && fs*osr<=384000);
                    assert(dac_common_burst(&g_cfg)==expected);
                    g_cfg.clk_source=DSPMAX_CLK_SRC_BCLK;
                    assert(dac_common_burst(&g_cfg)==expected);
                    assert(tda1541a_experimental(&g_cfg,osr)==(id==DP_TDA1541A && osr>normal));
                    g_cfg.clk_source=DSPMAX_CLK_SRC_EXT_MCLK;
                    if (!expected) continue;
                    bool exp=id==DP_TDA1541A && osr>normal;
                    assert(tda1541a_experimental(&g_cfg,osr)==exp);
                    if (exp) {
                        assert(fs*osr==352800 || fs*osr==384000);
                        assert(ext_mclk_pulses_per_frame(fs,osr,g_cfg.dac_mode)==64);
                    } else assert(!sim || fs*osr<=200000);
                    assert(dac_mode_uses_inverse_pins(g_cfg.dac_mode)==bal);
                    assert(!dac_mode_uses_inv_sm(g_cfg.dac_mode));
                    g_cfg.clk_source=DSPMAX_CLK_SRC_INTERNAL;
                    assert(!dac_common_burst(&g_cfg));
                    if (sim) {
                        assert(audio_engine_max_osr_for(g_cfg.dac_mode,fs)==normal);
                        dspmax_runtime_config_t internal=g_cfg;
                        gp20_normalize(&internal);
                        assert(internal.osr_factor==(exp ? normal : osr));
                        assert(!tda1541a_experimental(&internal,osr));
                    }
                    g_cfg.clk_source=DSPMAX_CLK_SRC_EXT_MCLK;
                    for (unsigned j=0;j<sizeof(sys)/sizeof(*sys);j++) {
                        unsigned period=dac_burst_period(&g_cfg,sys[j]);
                        g_cfg.clk_source=DSPMAX_CLK_SRC_BCLK;
                        assert(period==dac_burst_period(&g_cfg,sys[j]));
                        g_cfg.clk_source=DSPMAX_CLK_SRC_EXT_MCLK;
                        struct ram ram={0};
                        const uint16_t *ops=slow ? pcm_slow_program_instructions :
                            (sim||ad) ? sim_burst_program_instructions : pcm_burst_program_instructions;
                        unsigned n=(slow ? sizeof(pcm_slow_program_instructions) :
                            (sim||ad) ? sizeof(sim_burst_program_instructions) : sizeof(pcm_burst_program_instructions))/2;
                        unsigned off=32-(sim?9:0)-7-n;
                        for (unsigned k=0;k<n;k++) ram.instr_mem[off+k]=ops[k];
                        patch(&ram,off,sim||ad,slow,ad,f->width,period);
                        printf("%u %u %u %u %u %u %u %u",sim,f->width,bal,sys[j],fs*osr,period,slow,ad);
                        for (unsigned k=0;k<n;k++) printf(" %u",ram.instr_mem[off+k]);
                        puts("");
                    }
                }
            }
        }
    }
}
"""
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp)/"burst"
    subprocess.run(["gcc","-std=c11","-O2","-g","-Wall","-Wextra","-Werror",
                    "-fsanitize=undefined","-fno-sanitize-recover=all","-Isrc","-Itests/stubs",
                    "-x","c","-","-o",exe], input=code, text=True, check=True)
    cases = subprocess.check_output([exe], text=True).splitlines()

def trace(case):
    sim, bits, bal, sys, rate, period, slow, ad, *fields = map(int, case.split())
    half = period//2
    low = period-half
    exp = sim and rate>200000
    if exp:
        assert period*1e9/sys >= 156 and 1.001*sys/period <= 6.4e6
        assert half*1e9/sys >= 46 and low*1e9/sys >= 46
        if sys==480000000: assert period==76
        if sys==508000000: assert period==80
    else:
        assert low==half
    ops, labels = programs["pcm_slow" if slow else "sim_burst" if sim or ad else "pcm_burst"]
    assert ops[0]==("wait 1 irq 4", 2 if sim or ad else 0)
    # Begin with a pending IRQ. WAIT side-set takes effect even on a stall.
    pc = t = x = y = isr = pins = 0
    side = ops[0][1] ^ (ad<<1)
    if ad: assert "ad ? GPIO_OVERRIDE_INVERT : GPIO_OVERRIDE_NORMAL" in source
    expected = [(i*3+1)%4 for i in range(bits)]
    rises, data, falls = [], [], []
    while True:
        assert t < sys//rate
        op, new = ops[pc]
        nxt = (pc+1)%len(ops)
        imm = fields[pc] & 31
        delay = (fields[pc]>>8)&7
        if ad:
            if pc==labels["word"]:
                assert delay==7 and "31u | 0x1000u" in source
                new=0
            new ^= 2
        if ad and new&2 and not side&2: assert t==1
        if new & 1 and not side & 1:
            rises.append((t, new>>1, pins))
        if side & 1 and not new & 1:
            falls.append(t)
        if pc==0 and t:
            assert new>>1==sim and side>>1!=sim
            break
        if op.startswith("set y"): y=imm
        elif op.startswith("set x"): x=imm
        elif op=="out x, 2": x=expected[len(data)]
        elif op=="mov isr, x": isr=x
        elif op=="in x, 2": isr=(isr<<2)|x
        elif op=="mov pins, isr":
            pins=isr^12 if bal else isr&3
            data.append(t)
        elif op.startswith("jmp "):
            _,cond,target=op.split()
            if cond=="!y": jump=not y
            elif cond=="x--": jump=bool(x); x=(x-1)&0xffffffff
            else:
                assert cond=="y--"
                jump=bool(y); y=(y-1)&0xffffffff
            if jump: nxt=labels[target]
        else: assert op in ("nop","wait 1 irq 4")
        side,pc=new,nxt
        # Delay belongs to the instruction just executed, including taken JMPs.
        t+=1+delay
    assert len(rises)==len(data)==len(falls)==bits
    assert t==2+bits*period+4*sim+11*ad
    if ad:
        assert (sys*1000//(rate*1001)-t)*1e9/sys > 60
        assert (t-rises[-1][0])*1e9/sys > 40 and (rises[0][0]-1)*1e9/sys > 40
    if ad or slow: assert sys/period <= 8.4e6 and half*1e9/sys>40
    if sim:
        # Minimum LE high to the next word (including WAIT+SET), even
        # at +1000 ppm and one extra cycle of synchronizer uncertainty.
        assert (sys*1000//(rate*1001)-1+2-t)*1e9/sys >= 32
        assert (t-rises[-1][0])*1e9/sys >= 46
    assert t+4 < sys*1000//(rate*1001)
    for i,(edge,le,value) in enumerate(rises):
        assert edge==2+7*ad+low+period*i and falls[i]-edge==half
        assert le==(1 if ad else 0 if sim or i<2 else 1)
        assert value&3==expected[i]
        if bal: assert value>>2==(expected[i]^3)
        assert (edge-data[i])*1e9/sys >= (32 if sim else 15)
        assert (data[i+1] if i+1<bits else t)-edge >= half
    assert sys/period <= (6.4e6 if exp else 4e6 if sim else 16.9e6 if bits==18 else 20e6 if bits==20 else 25e6)

assert sum(1 for c in cases if c.startswith("1 ") and int(c.split()[4])>200000)==108
assert len(cases)>=2322+108
for case in cases:
    trace(case)
print("PASS:",len(cases),"burst configurations, data polarity, latch, margin and fixed BCK")
