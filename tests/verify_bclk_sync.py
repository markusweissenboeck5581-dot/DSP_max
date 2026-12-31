# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
"""Trace the actual GP11 counter and compare nominal PLL clock grids offline."""
from fractions import Fraction
from pathlib import Path

source = Path("pio/bclk_frame.pio").read_text()
engine = Path("src/audio_engine.c").read_text()
assert "64u / osr_factor" in engine and "bclk_frame_program_init(" in engine
assert "pulses - 1u" in source and "pio_interrupt_clear(pio, 4)" in source
ops = [line.strip() for line in source.split(".program bclk_frame")[1].split(".wrap\n")[0].splitlines()
       if line.strip() and not line.strip().startswith(".") and not line.endswith(":")]
assert len(ops)==7 and source.index("wait 0 gpio 12")<source.index(".wrap_target")

def trace(period, osr, phase):
    events = []
    pc = x = 0
    for t in range(int(273*period)):
        bit = t/period+phase
        op = ops[pc]
        nxt = pc+1
        if op.startswith("wait"):
            _,level,_,pin = op.split()
            assert pin in ("11","12")
            high = (int(bit)%64>=32 if pin=="12" else bit%1>=0.5)
            if high != bool(int(level)):
                continue
        elif op=="mov x, y":
            x = 64//osr-1
        elif op=="jmp x-- pulse":
            if x:
                nxt=3
            x-=1
        else:
            assert op=="irq nowait 4"
            events.append(int(bit))
            if len(events)==3*osr:
                break
        pc = 2 if nxt==len(ops) else nxt
    assert events==[64+(i+1)*(64//osr) for i in range(3*osr)], (period,osr,phase,events)

cases=0
for family,core in ((44100,508000000),(48000,480000000)):
    for multiple in (1,2,4):
        for osr in (1,2,4,8,16):
            if multiple*osr>16:
                continue
            for hz in (307200000,core):
                for phase in (0.25,13.7,31.99,46.2,63.125):
                    trace(hz/(family*multiple*64*1.001),osr,phase)
                    cases+=1

# Laboratory model only. These frequencies do not configure any PLL.
for fs,refdiv,fbdiv,post in ((44100,2,147,2),(48000,1,120,3)):
    ref = 12000000//refdiv
    vco = ref*fbdiv
    assert ref>=5000000 and 750000000<=vco<=1600000000
    hz = vco//post
    assert hz==fs*10000
    for osr in (1,2,4,8,16):
        assert hz%(fs*osr)==0
        # A prospective dedicated PCM1704 burst with 12 SYS ticks per half.
        # Include the 1000 ppm fast source and four cycles for counter/WAIT.
        assert hz*1000//(fs*osr*1001) > 24*24+4
        assert 24*1e9/hz>=40 and 12*1e9/hz>=14
        assert Fraction(hz*1000000,fs*osr*1000050).denominator>1
print("PASS:",cases,"GP11 counter traces, both clock families and 441/480 MHz offline model")
