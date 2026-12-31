# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
"""Check the real instruction streams, including both OLED configurations."""
from pathlib import Path
import random
import re

root = Path(__file__).resolve().parents[1]


def assemble(name):
    instructions, labels = [], {}
    source = (root / "pio" / (name + ".pio")).read_text().split("% c-sdk")[0]
    for line in source.splitlines():
        op = line.split(";")[0].strip()
        if op.endswith(":"):
            labels[op.split()[-1][:-1]] = len(instructions)
        elif op and not op.startswith("."):
            instructions.append(op)
    return instructions, labels


def size(name):
    return len(assemble(name)[0])


assert size("i2s_slave_in") + size("mclk_out") <= 32
for display in [0, size("oled_spi")]:
    used = size("lrclk_measure") + display + size("spdif_rx")
    assert used <= 32, used
# PIO1 contains one serializer, optionally inverse and the GP20 counter.
assert size("dem_clk_out") + 5 + 11 + size("dac_out_tda_sim_bal_n") <= 32
assert size("dem_clk_out") + size("dac_out_york") <= 32
for path in (root / "pio").glob("dac_out*.pio"):
    used = size(path.stem)
    if path.stem in ("dac_out_burrbrown", "dac_out_tda_sim"):
        used += size("dac_out_tda_sim_bal_n")
    assert used <= 32

ops, labels = assemble("spdif_rx")
code = []
for op in ops:
    m = re.fullmatch(r"(.+?)(?: \[(\d+)\])?", op)
    code.append((m[1], 1 + int(m[2] or 0)))
rng = random.Random(42)
levels = []
for frame in range(32):
    for pre in ("11100010" if frame else "11101000", "11100100"):
        polarity = levels[-1] if levels else 0
        levels.extend(int(i) ^ polarity for i in pre)
        data = rng.getrandbits(24)
        data |= (data.bit_count() & 1) << 27
        for i in range(28):
            levels.append(levels[-1] ^ 1)
            levels.append(levels[-1] ^ ((data >> i) & 1))


def simulate(sys, rate, phase, invert):
    div = int(sys * 256 / (46000 * 128 * 16))
    period = sys / (128 * rate)
    pc, x, cycle = 0, 0, -2
    result = []
    while True:
        t = (cycle * div + phase) // 256
        idx = int(t // period)
        if idx >= len(levels) or pc == labels["glitch"]:
            return result
        pin = (levels[idx] ^ invert) if idx >= 0 else 0
        op, ticks = code[pc]
        pc = (pc + 1) % len(code)
        cycle += ticks
        if op.startswith("wait "):
            if pin != int(op[5]):
                pc -= 1
        elif op == "in pins, 1":
            result.append(pin ^ invert)
        elif op == "set x, 3":
            x = 3
        elif op.startswith("jmp "):
            if op.startswith("jmp x--"):
                take = x != 0
                x = (x - 1) & 0xffffffff
            else:
                take = not op.startswith("jmp pin") or pin
            if take:
                pc = labels[op.split()[-1]]
        else:
            assert op == "nop", op


for sys in (512000000, 307200000):
    for fs in (44100, 48000):
        for ppm in (-1000, 0, 1000):
            for phase in (0, 127, 255):
                for invert in (0, 1):
                    recovered = simulate(sys, fs*(1 + ppm/1e6), phase, invert)
                    assert recovered == levels[3*invert:], (sys, fs, ppm, phase, invert, len(recovered))
    for fs in (88200, 96000, 176400, 192000):
        for phase in (0, 127, 255):
            for invert in (0, 1):
                assert len(simulate(sys, fs, phase, invert)) < 128*8, fs
print("PASS: PIO instruction budgets and edge recovery at 512 and 307.2 MHz")
