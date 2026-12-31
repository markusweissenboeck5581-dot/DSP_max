# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
"""Execute three frames of the PIO sources, including wrapped continuous entry."""
from pathlib import Path


def simulate(name, bits, cycles):
    ad = name == "dac_out_ad"
    inv = name == "dac_out_tda_sim_bal_n"
    source = Path("pio", (name if inv else "dac_out_burrbrown") + ".pio").read_text()
    body = source.split(".program " + name + "\n")[1].split(".wrap\n")[0]
    labels, ops = {}, []
    for line in body.splitlines():
        line = line.split(";")[0].strip()
        if line.endswith(":"):
            labels[line[:-1].split()[-1]] = len(ops)
        elif line and not line.startswith("."):
            op, _, side = line.partition("side")
            ops.append((op.strip(), int(side or "0", 0)))
    pause = cycles - 2*bits
    entry = labels["pause" if ad else "latch_loop"] if pause else labels["bitloop" if inv else "msb"]
    isr = bits - (2 if inv or ad else 4)
    x = y = pause-2 if pause else (bits-2 if inv else 0)
    pc = entry
    out, clk, le = [], [], []
    for t in range(3*cycles):
        op, side = ops[pc]
        pc += 1
        if op == "out pins, 2":
            out.append(t)
        elif op.startswith("jmp x--"):
            if x:
                pc = labels[op.split()[-1]]
            x = (x-1) & 0xffffffff
        elif op == "mov x, isr":
            x = isr
        elif op == "mov x, y":
            x = y
        else:
            assert op == "nop", op
        if pc == len(ops):
            pc = entry
        if side & 1:
            clk.append(t)
        le.append(side >> 1)
    assert pc == entry
    assert out == [frame*cycles+pause+2*b for frame in range(3) for b in range(bits)]
    if not inv:
        assert clk == [t+1 for t in out]
        low = pause-1 if ad else pause+4
        assert le == ([0]*low+[1]*(cycles-low))*3
    return out


for bits, cycles in [(16,40), (18,40), (20,48), (24,54), (20,40), (24,48)]:
    inverse = simulate("dac_out_tda_sim_bal_n", bits, cycles)
    assert simulate("dac_out_burrbrown", bits, cycles) == inverse
    if (bits,cycles) in [(18,40), (20,48)]:
        assert simulate("dac_out_ad", bits, cycles) == inverse
