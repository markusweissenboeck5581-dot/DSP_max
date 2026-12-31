# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
"""Execute both PIO programs in core cycles with an always-fed output FIFO."""
from pathlib import Path
import re

source = Path("pio/dac_out_york.pio").read_text()
assert "sm_config_set_out_shift(&c, false, true, 32)" in source
assert "sm_config_set_clkdiv(&c, 1.0f)" in source
assert "sm_config_set_sideset_pins(&c, DSPMAX_DAC_OUT_BCKO_PIN)" in source
assert ".side_set 2" in source
assert "pio_interrupt_clear(pio, 4)" in source
# Both lanes must observe the same flag on the same divider enable.
for name in ("burrbrown", "tda_sim", "tda_sim_bal_n"):
    lane = Path("pio", f"dac_out_{name}.pio").read_text()
    assert re.findall(r"wait 1 irq (\d+)", lane) == ["4"] * lane.count(".program ")
assert "irq nowait 5" not in source
assert "(op & 0x700u) == 0x500u" in source and "((half-8u) << 8)" in source


def assemble(name):
    body = source.split(".program "+name)[1].split(".program")[0].split("% c-sdk")[0]
    ops, labels = [], {}
    for line in body.splitlines():
        line = line.partition(";")[0].strip()
        if line.endswith(":"):
            labels[line[:-1]] = len(ops)
        elif line and not line.startswith("."):
            op, side, delay = re.fullmatch(r"(.*?)(?:\s+side (\d))?(?: \[(\d)\])?", line).groups()
            ops.append((op.strip(), int(side or 0), int(delay or 0)))
    return ops, labels


counter, ctargets = assemble("york_frame")
bus, targets = assemble("dac_out_york")
assert len(counter)+len(bus) <= 32
pairs = [(0x800001, 0x7ffffe), (0, 0xffffff), (0xabcd12, 0x765432), (1, 0)]
bits = [((l >> j) & 1) | (((r >> j) & 1) << 1) for l, r in pairs for j in range(23, -1, -1)]


def simulate(sys, mclk, duty, phase, half):
    period = sys/mclk
    cp = pc = cx = x = consumed = wait = pins = side = 0
    irq = False
    events, clocks, falls = [], [], []
    for t in range(int(period*170)):
        sample = (t-2)/period + phase
        op = counter[cp][0]
        nxt = (cp+1) % len(counter)
        if op.startswith("wait "):
            assert op in ("wait 1 gpio 20", "wait 0 gpio 20")
            if (sample % 1 < duty) != (op[5]=="1"):
                nxt = cp
        elif op == "mov x, y":
            cx = 31
        elif op.startswith("set x, "):
            cx = int(op.split()[-1])
        elif op.startswith("jmp x-- "):
            if cx:
                nxt = ctargets[op.split()[-1]]
            cx -= 1
        else:
            assert op in ("irq 4", "irq nowait 4") and not irq
            irq = True
            events.append(int(sample))
        cp = nxt
        if wait:
            wait -= 1
            continue
        op, next_side, delay = bus[pc]
        nxt = (pc+1) % len(bus)
        if side & 2 and not next_side & 2:
            falls.append(t)
        if side & 1 and not next_side & 1:
            assert t-clocks[-1][0] == half
        old, side = side, next_side
        if len(falls)==4:
            break
        if op == "wait 1 irq 4":
            if not irq:
                continue
            irq = False
        elif op == "out pins, 2":
            assert not side & 1
            pins = bits[consumed]
            consumed += 1
        elif op.startswith("set x, "):
            x = int(op.split()[-1])
        elif op.startswith("jmp x-- "):
            if x:
                nxt = targets[op.split()[-1]]
            x -= 1
        else:
            assert op == "nop"
        if side & 1 and not old & 1:
            clocks.append((t, side>>1, pins))
        wait = half-8 if delay==5 else delay
        pc = nxt
    assert len(clocks)==consumed==96 and len(falls)==len(events)==4
    assert [i-events[0] for i in events]==[0,32,64,96]
    for i, pair in enumerate(pairs):
        word = clocks[24*i:24*i+24]
        assert [ws for _,ws,_ in word]==[0]*2+[1]*22
        assert all(t-word[0][0]==2*j*half for j,(t,_,_) in enumerate(word))
        assert falls[i]-word[-1][0]==half
        if i:
            assert word[0][0]-falls[i-1] >= half
            assert abs(word[1][0]-clocks[24*i-23][0]-32*period)<1.001
        for channel in range(2):
            data = 0
            for _,_,pins in word:
                data = (data<<1) | ((pins>>channel)&1)
            assert data==pair[channel]


cases = 0
for sys, nominal in ((508,14),(480,12),(512,14),(307.2,8)):
    for mclk in (22.5792,24.576):
        half = 13 if sys>=508 and mclk==24.576 else nominal
        for duty in (.45,.5,.55):
            for phase in range(64):
                simulate(sys,mclk,duty,phase/64,half)
                cases += 1
print(f"PASS: {cases} York timings, 32 GP20 clocks, 24 GP14 pulses, stereo MSB, WCLK")
