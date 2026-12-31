# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
"""Design model only. No GP14 York firmware or electrical delays simulated."""
from fractions import Fraction
from math import sqrt

FAMILIES = (22579200, 24576000)
# 12 MHz crystal, default REFDIV=1, integer post-divider, no extra clk_sys divider.
CORES = sorted({12*n//d for n in range(63, 134) for d in (2, 3)
                if 450*d < 12*n <= 512*d})


def metrics(core, mclk, offset=0):
    # Relative York frequency error in ppm. Fixed synchronizer latency cancels.
    step = Fraction(core*10**12, mclk*(10**6+offset))
    frame = step*32
    tick = 1000/core
    # Exact long-run RMS of quantized conversion intervals and phase error
    # (mean latency removed) over the complete repeating phase sequence.
    p = float(frame % 1)
    rms = tick*sqrt(p*(1-p))
    tie = tick*sqrt((1-frame.denominator**-2)/12)
    # A: mirror every MCLK edge. B: issue 24 clocks, start on each 32nd edge.
    # Reserve >=32 core cycles for control and return to WAIT in B.
    half = int((frame-32)//48)
    return frame, rms, tie, int(step)*tick, half


def simulate(core, mclk, ppm):
    frame, rms, _, amin, half = metrics(core, mclk, ppm)
    num, den = frame.numerator, frame.denominator
    tick = 1000/core
    assert half*tick >= 14 and 2*half*tick >= 40
    # Edge capture on the next core tick. A uses the second rising edge
    # after WCLK falls, B uses the second rising edge in the burst.
    # Start on falling MCLK, 50% duty. Integer arithmetic avoids rounding.
    for phase in (0, 1, 17, 63):
        def capture(k):
            return (k*num + phase*den + 64*den-1)//(64*den)

        prev_a = prev_b = None
        for i in range(513):
            k = 64*i
            start = capture(k)
            a, b = capture(k+3), start + 3*half
            assert capture(k+64)-start >= 48*half+32
            if prev_a is not None:
                for delta in (a-prev_a, b-prev_b):
                    assert 0 <= delta-num//den <= int(num % den != 0)
            prev_a, prev_b = a, b
    return rms, amin


for mclk in FAMILIES:
    for core in CORES:
        frame, rms, tie, amin, half = metrics(core, mclk)
        stress = max(simulate(core, mclk, ppm)[0] for ppm in (-100, -50, 0, 50, 100))
        if core in (468, 474, 480, 492, 508, 512):
            print(f"{mclk} {core} MHz: word={float(frame):.5f} A_min={amin:.3f} ns "
                  f"B_div={2*half} B_min={2000*half/core:.3f} ns "
                  f"period_rms={rms:.3f} ns stress={stress:.3f} ns TIE={tie:.3f} ns")
    best = min(CORES, key=lambda core: metrics(core, mclk)[1])
    assert best == (508 if mclk == FAMILIES[0] else 480)
assert metrics(512, FAMILIES[1])[3] < 40 < metrics(492, FAMILIES[1])[3]
assert metrics(480, FAMILIES[1])[0] == 625
assert metrics(480, FAMILIES[1], 50)[2] > 0.60
print(f"PASS: GP14 model, {len(CORES)} PLL settings, two families, five offsets, four phases")
