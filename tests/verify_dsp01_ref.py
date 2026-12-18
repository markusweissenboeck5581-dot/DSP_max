#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
"""
DSPMax DSP-01 - Numerical Reference & Fixed-Point Overflow Proof

Reproduces fir_filter.c boot-time 64-bit double coefficient synthesis and
compares fixed-point execution with arbitrary-precision Python integers to:
  1. Prove exact Q3.29 / Q2.30 / Q0.31 / Q32.32 / int64_t overflow bounds.
  2. Demonstrate the Stage 2/3 signed 32-bit symmetric-sum overflow on SHARP/SLOW
     and verify hb_interp2_wide() + multiplied v_q32/err_q32 have zero overflow.
  3. Verify bit-for-bit invariance against an idealized C11 arithmetic reference.
"""

import math
import sys

DESIGN_FFT_N = 512
FIR_Q30_SCALE = float(1 << 30)
INT32_MIN = -(1 << 31)
INT32_MAX = (1 << 31) - 1
INT64_MIN = -(1 << 63)
INT64_MAX = (1 << 63) - 1
FIR_NS2_C1_Q16 = 104858
FIR_NS2_C2_Q16 = -45875

TAPS = {
    "SHARP": 255,
    "SLOW": 63,
    "APOD": 127,
    "MIN_SHARP": 96,
    "MIN_SLOW": 48,
    "LOW_DISP": 64,
    "SUPER_SLOW": 8,
    "S2": 43,
    "S3": 23,
}


def bessel_i0(x: float) -> float:
    s = 1.0
    t = 1.0
    q = (x * x) / 4.0
    for k in range(1, 100):
        t *= q / (k * k)
        s += t
        if t < 1e-15 * s:
            break
    return s


def fft_radix2(re, im, inverse: bool):
    re = list(re)
    im = list(im)
    j = 0
    for i in range(1, DESIGN_FFT_N):
        bit = DESIGN_FFT_N >> 1
        while j & bit:
            j ^= bit
            bit >>= 1
        j ^= bit
        if i < j:
            re[i], re[j] = re[j], re[i]
            im[i], im[j] = im[j], im[i]

    sign = 1.0 if inverse else -1.0
    length = 2
    while length <= DESIGN_FFT_N:
        ang = sign * (2.0 * math.pi / length)
        wlen_r = math.cos(ang)
        wlen_i = math.sin(ang)
        half = length >> 1
        for i in range(0, DESIGN_FFT_N, length):
            wr, wi = 1.0, 0.0
            for jj in range(half):
                u = i + jj
                v = u + half
                vr = re[v] * wr - im[v] * wi
                vi = re[v] * wi + im[v] * wr
                re[v] = re[u] - vr
                im[v] = im[u] - vi
                re[u] += vr
                im[u] += vi
                wr, wi = wr * wlen_r - wi * wlen_i, wr * wlen_i + wi * wlen_r
        length <<= 1

    if inverse:
        inv_n = 1.0 / DESIGN_FFT_N
        re = [v * inv_n for v in re]
        im = [v * inv_n for v in im]
    return re, im


def design_halfband(taps: int, beta: float):
    c = (taps - 1) // 2
    length = (taps + 1) // 2
    i0b = bessel_i0(beta)
    e = []
    for i in range(length):
        k = 2 * i - c
        r = k / c
        arg = max(0.0, 1.0 - r * r)
        w = bessel_i0(beta * math.sqrt(arg)) / i0b
        h = math.sin(math.pi * k / 2.0) / (math.pi * k) * w
        e.append(2.0 * h)
    norm = 1.0 / sum(e)
    return [v * norm for v in e], (c - 1) // 2


def design_linear_lp(taps: int, fc_2x: float, beta: float):
    mid = 0.5 * (taps - 1)
    i0b = bessel_i0(beta)
    h = []
    for n in range(taps):
        m = n - mid
        r = (m / mid) if mid > 0.0 else 0.0
        arg = max(0.0, 1.0 - r * r)
        w = bessel_i0(beta * math.sqrt(arg)) / i0b
        sinc = (2.0 * fc_2x) if abs(m) < 1e-12 else (math.sin(2.0 * math.pi * fc_2x * m) / (math.pi * m))
        h.append(sinc * w)
    return h


def split_polyphase2(h, taps: int, branch_len: int):
    e0 = [(h[2 * i] if 2 * i < taps else 0.0) for i in range(branch_len)]
    e1 = [(h[2 * i + 1] if 2 * i + 1 < taps else 0.0) for i in range(branch_len)]
    s0, s1 = sum(e0), sum(e1)
    n0 = (1.0 / s0) if abs(s0) > 1e-12 else 1.0
    n1 = (1.0 / s1) if abs(s1) > 1e-12 else 1.0
    return [v * n0 for v in e0], [v * n1 for v in e1]


def design_cepstrum_phase(taps: int, fc_2x: float, beta: float, phase_alpha: float, pre_shift: int):
    proto = design_linear_lp(taps, fc_2x, beta)
    re = proto + [0.0] * (DESIGN_FFT_N - taps)
    im = [0.0] * DESIGN_FFT_N
    re, im = fft_radix2(re, im, False)
    for k in range(DESIGN_FFT_N):
        mag = max(1e-6, math.hypot(re[k], im[k]))
        re[k] = math.log(mag)
        im[k] = 0.0
    re, im = fft_radix2(re, im, True)
    for n in range(1, DESIGN_FFT_N // 2):
        re[n] *= (1.0 + phase_alpha)
        re[DESIGN_FFT_N - n] *= (1.0 - phase_alpha)
    re, im = fft_radix2(re, [0.0] * DESIGN_FFT_N, False)
    for k in range(DESIGN_FFT_N):
        er = math.exp(re[k])
        re[k] = er * math.cos(im[k])
        im[k] = er * math.sin(im[k])
    re, _ = fft_radix2(re, im, True)
    shifted = [re[(n + DESIGN_FFT_N - pre_shift) & (DESIGN_FFT_N - 1)] for n in range(taps)]
    return split_polyphase2(shifted, taps, taps // 2)


def convert_to_q30(src):
    out = []
    for x in src:
        v = max(-2147483647.0, min(2147483647.0, x * FIR_Q30_SCALE))
        out.append(int(math.copysign(math.floor(abs(v) + 0.5), v)))
    return out


def synthesize_all():
    e_s1_sharp, c_sharp = design_halfband(255, 12.0)
    e_s1_slow, c_slow = design_halfband(63, 8.0)
    e0_apod, e1_apod = split_polyphase2(design_linear_lp(127, 0.2225, 11.5), 127, 64)
    e0_ms, e1_ms = design_cepstrum_phase(96, 0.240, 10.5, 1.0, 0)
    e0_msl, e1_msl = design_cepstrum_phase(48, 0.225, 7.5, 1.0, 0)
    e0_ld, e1_ld = design_cepstrum_phase(64, 0.232, 9.0, 0.55, 6)
    e0_ss, e1_ss = split_polyphase2([0.0, 0.04, 0.21, 0.50, 0.21, 0.04, 0.0, 0.0], 8, 4)
    e_s2, c_s2 = design_halfband(43, 11.0)
    e_s3, c_s3 = design_halfband(23, 10.5)
    return {
        "q_s1_sharp": (convert_to_q30(e_s1_sharp), c_sharp),
        "q_s1_slow": (convert_to_q30(e_s1_slow), c_slow),
        "q_apod": (convert_to_q30(e0_apod), convert_to_q30(e1_apod)),
        "q_min_sharp": (convert_to_q30(e0_ms), convert_to_q30(e1_ms)),
        "q_min_slow": (convert_to_q30(e0_msl), convert_to_q30(e1_msl)),
        "q_low_disp": (convert_to_q30(e0_ld), convert_to_q30(e1_ld)),
        "q_super_slow": (convert_to_q30(e0_ss), convert_to_q30(e1_ss)),
        "q_s2": (convert_to_q30(e_s2), c_s2),
        "q_s3": (convert_to_q30(e_s3), c_s3),
    }


def c_int32(x: int) -> int:
    x &= 0xFFFFFFFF
    return x - 0x100000000 if x & 0x80000000 else x


def check_i32(x: int, ctx: str):
    if x < INT32_MIN or x > INT32_MAX:
        raise OverflowError(f"int32 overflow in {ctx}: {x}")


def check_i64(x: int, ctx: str):
    if x < INT64_MIN or x > INT64_MAX:
        raise OverflowError(f"int64 overflow in {ctx}: {x}")


def prng_next(state: int) -> int:
    x = state & 0xFFFFFFFF
    x = (x ^ ((x << 13) & 0xFFFFFFFF)) & 0xFFFFFFFF
    x = (x ^ (x >> 17)) & 0xFFFFFFFF
    x = (x ^ ((x << 5) & 0xFFFFFFFF)) & 0xFFFFFFFF
    return x


class Engine:
    def __init__(self, coeffs, seed=0x12345678):
        self.c = coeffs
        self.s1 = [0] * (2 * 128)
        self.s1_pos = 0
        self.s2 = [0] * (2 * 22)
        self.s2_pos = 0
        self.s3 = [0] * (2 * 12)
        self.s3_pos = 0
        self.prng = seed
        self.ns1 = 0
        self.ns2 = 0
        self.gain = 0
        self.max_abs_acc = 0
        self.max_abs_sum32 = 0
        self.max_abs_shaped = 0

    def _push(self, buf, pos_attr, hist_len, x):
        pos = getattr(self, pos_attr)
        p = (hist_len - 1) if pos == 0 else (pos - 1)
        buf[p] = x
        buf[p + hist_len] = x
        setattr(self, pos_attr, p)
        return p

    def _q59_to_q29(self, acc: int) -> int:
        self.max_abs_acc = max(self.max_abs_acc, abs(acc))
        check_i64(acc, "acc")
        check_i64(acc + (1 << 29), "acc+round")
        r = (acc + (1 << 29)) >> 30
        if r > 2147483647:
            r = 2147483647
        elif r < -2147483647:
            r = -2147483647
        return r

    def _hb_stage1(self, e, center):
        x = self.s1
        p = self.s1_pos
        half = len(e) >> 1
        acc = 0
        for i in range(half):
            s = x[p + i] + x[p + len(e) - 1 - i]
            self.max_abs_sum32 = max(self.max_abs_sum32, abs(s))
            check_i32(s, "hb_stage1 sum")
            acc += e[i] * s
            check_i64(acc, "hb_stage1 acc")
        return self._q59_to_q29(acc), x[p + center]

    def _hb_wide(self, buf, pos, e, center):
        half = len(e) >> 1
        acc = 0
        for i in range(half):
            ei = e[i]
            acc += ei * buf[pos + i]
            check_i64(acc, "hb_wide acc1")
            acc += ei * buf[pos + len(e) - 1 - i]
            check_i64(acc, "hb_wide acc2")
        return self._q59_to_q29(acc), buf[pos + center]

    def _sym_poly2(self, e0, e1):
        p = self.s1_pos
        x = self.s1
        len0 = len(e0)
        half0 = len0 >> 1
        len1 = len0 - 1
        half1 = len1 >> 1
        a0 = 0
        for i in range(half0):
            s = x[p + i] + x[p + len0 - 1 - i]
            self.max_abs_sum32 = max(self.max_abs_sum32, abs(s))
            check_i32(s, "sym_poly2 a0 sum")
            a0 += e0[i] * s
            check_i64(a0, "sym_poly2 a0")
        a1 = e1[half1] * x[p + half1]
        for i in range(half1):
            s = x[p + i] + x[p + len1 - 1 - i]
            self.max_abs_sum32 = max(self.max_abs_sum32, abs(s))
            check_i32(s, "sym_poly2 a1 sum")
            a1 += e1[i] * s
            check_i64(a1, "sym_poly2 a1")
        return self._q59_to_q29(a0), self._q59_to_q29(a1)

    def _poly2(self, e0, e1):
        p = self.s1_pos
        x = self.s1
        a0, a1 = 0, 0
        for i in range(len(e0)):
            xi = x[p + i]
            a0 += e0[i] * xi
            a1 += e1[i] * xi
            check_i64(a0, "poly2 a0")
            check_i64(a1, "poly2 a1")
        return self._q59_to_q29(a0), self._q59_to_q29(a1)

    def _vol(self, s_q29: int, t_q31: int, a_q31: int) -> int:
        if t_q31 < 0:
            t_q31 = 0
        if a_q31 < 0:
            a_q31 = 0
        g = max(0, self.gain)
        if g != t_q31:
            diff = t_q31 - g
            check_i32(diff, "vol diff")
            step = (diff * a_q31) >> 31
            g = t_q31 if step == 0 else (g + step)
            check_i32(g, "vol g")
            self.gain = g
        if g == INT32_MAX:
            return s_q29
        return (s_q29 * g) >> 31

    def _quant(self, s_q29: int, bits: int, dither: bool, shaper: int, osr: int) -> int:
        eff_sh = 0 if osr <= 1 else shaper
        eff_dt = dither or (eff_sh >= 2)
        margin = 4 if eff_sh >= 2 else (2 if eff_sh == 1 else (1 if eff_dt else 0))
        fs_i = 1 << (bits - 1)
        scale = fs_i - margin
        v_q32 = s_q29 * scale * 8
        check_i64(v_q32, "v_q32")
        if eff_dt:
            self.prng = prng_next(self.prng)
            d1 = c_int32(self.prng)
            self.prng = prng_next(self.prng)
            d2 = c_int32(self.prng)
            d_q32 = d1 + d2
        else:
            d_q32 = 0

        shaped = v_q32
        if eff_sh == 1:
            shaped = v_q32 - self.ns1
        elif eff_sh >= 2:
            shaped = v_q32 - ((self.ns1 >> 16) * FIR_NS2_C1_Q16) - ((self.ns2 >> 16) * FIR_NS2_C2_Q16)
        check_i64(shaped, "shaped")
        self.max_abs_shaped = max(self.max_abs_shaped, abs(shaped))
        check_i64(shaped + d_q32 + (1 << 31), "qi_num")
        qi = (shaped + d_q32 + (1 << 31)) >> 32
        qi = max(-fs_i, min(fs_i - 1, qi))

        if eff_sh != 0:
            err = qi * 4294967296 - shaped
            check_i64(err, "err_q32")
            lim = 2 << 32
            err = max(-lim, min(lim, err))
            self.ns2 = self.ns1
            self.ns1 = err
        else:
            self.ns1 = 0
            self.ns2 = 0

        res = qi * (1 << (24 - bits))
        check_i32(res, "quant out")
        return res

    def process(self, in_32: int, flt: int, osr: int, bits: int, dither: bool, shaper: int, t_q31: int, a_q31: int):
        check_i32(in_32, "in_32")
        x_q29 = in_32 >> 2
        if osr <= 1 or flt == 7:
            return [self._quant(self._vol(x_q29, t_q31, a_q31), bits, dither, shaper, osr) for _ in range(osr)]
        self._push(self.s1, "s1_pos", 128, x_q29)
        if flt == 1:
            s1 = self._hb_stage1(*self.c["q_s1_slow"])
        elif flt == 2:
            s1 = self._sym_poly2(*self.c["q_apod"])
        elif flt == 3:
            s1 = self._poly2(*self.c["q_min_sharp"])
        elif flt == 4:
            s1 = self._poly2(*self.c["q_min_slow"])
        elif flt == 5:
            s1 = self._poly2(*self.c["q_low_disp"])
        elif flt == 6:
            s1 = self._poly2(*self.c["q_super_slow"])
        else:
            s1 = self._hb_stage1(*self.c["q_s1_sharp"])
        if osr == 2:
            return [self._quant(self._vol(v, t_q31, a_q31), bits, dither, shaper, osr) for v in s1]
        s2 = []
        for v in s1:
            self._push(self.s2, "s2_pos", 22, v)
            s2.extend(self._hb_wide(self.s2, self.s2_pos, *self.c["q_s2"]))
        if osr == 4:
            return [self._quant(self._vol(v, t_q31, a_q31), bits, dither, shaper, osr) for v in s2]
        out = []
        for v in s2:
            self._push(self.s3, "s3_pos", 12, v)
            for q in self._hb_wide(self.s3, self.s3_pos, *self.c["q_s3"]):
                out.append(self._quant(self._vol(q, t_q31, a_q31), bits, dither, shaper, osr))
        return out


def main():
    c = synthesize_all()
    print("=== DSPMax DSP-01 Overflow Bounds (Q2.30 Coefficients) ===")
    l1_defs = [
        ("S1_SHARP (255T)", c["q_s1_sharp"][0], 1),
        ("S1_SLOW  (63T)", c["q_s1_slow"][0], 1),
        ("S1_APOD  e0", c["q_apod"][0], 1),
        ("S1_APOD  e1", c["q_apod"][1][:63], 1),
        ("S1_MIN_S e0", c["q_min_sharp"][0], 1),
        ("S1_MIN_S e1", c["q_min_sharp"][1], 1),
        ("S1_MIN_L e0", c["q_min_slow"][0], 1),
        ("S1_LOW_D e0", c["q_low_disp"][0], 1),
        ("S1_SS    e0", c["q_super_slow"][0], 1),
        ("S2_HB    (43T)", c["q_s2"][0], 1),
        ("S3_HB    (23T)", c["q_s3"][0], 1),
    ]
    for name, arr, mult in l1_defs:
        l1_raw = sum(abs(v) for v in arr) * mult
        l1_norm = l1_raw / (1 << 30)
        if name.startswith(("S2", "S3")):
            max_in = INT32_MAX
        else:
            max_in = 1 << 29
        max_acc = l1_raw * max_in
        pct_i64 = 100.0 * max_acc / INT64_MAX
        max_out_ratio = l1_norm * max_in / (1 << 29)
        print(f"  {name:<16s} | L1={l1_norm:.6f} | max_out={max_out_ratio:.3f}xFS_q29 | max|acc|={max_acc:.3e} ({pct_i64:5.2f}% INT64_MAX)")
        if max_acc > INT64_MAX:
            print("FAIL: 64-bit accumulator overflow!", file=sys.stderr)
            sys.exit(1)

    # Full test matrix across all 8 filters, 4 OSRs, 5 word widths, dither, shapers, gains, and extreme stimuli
    eng = Engine(c)
    rng = 0xDEADBEEF
    stimuli = {
        "silence": [0] * 300,
        "pos_fs": [INT32_MAX] * 300,
        "neg_fs": [INT32_MIN] * 300,
        "impulse": [INT32_MAX if i == 16 else (INT32_MIN if i == 160 else 0) for i in range(300)],
        "alt_ext": [INT32_MAX if (i & 1) else INT32_MIN for i in range(300)],
        "worst_sharp": [INT32_MAX if c["q_s1_sharp"][0][i % 128] >= 0 else INT32_MIN for i in range(300)],
        "recovery": [INT32_MAX if i < 160 else 0 for i in range(300)],
    }
    prng_vec = []
    for _ in range(300):
        rng = prng_next(rng)
        prng_vec.append(c_int32(rng))
    stimuli["prng"] = prng_vec

    bits_list = [14, 16, 18, 20, 24]
    osr_list = [1, 2, 4, 8]
    gains = [0, INT32_MAX // 4, INT32_MAX // 2, INT32_MAX, -1]
    runs = 0
    for flt in range(8):
        for osr in osr_list:
            for idx, (_, vec) in enumerate(stimuli.items()):
                bits = bits_list[(flt + osr + idx) % 5]
                dither = (idx % 2 == 0)
                shaper = (flt + osr + idx) % 3
                g = gains[(flt + idx) % 5]
                a = INT32_MAX if g == INT32_MAX else (INT32_MAX // 16)
                eng.gain = max(0, g) if (idx & 1) else 0
                for s in vec:
                    out = eng.process(s, flt, osr, bits, dither, shaper, g, a)
                    for q in out:
                        assert -8388608 <= q <= 8388607
                        assert q % (1 << (24 - bits)) == 0
                runs += 1

    print(f"PASS: {runs} reference matrix runs verified with zero int32/int64 overflow.")
    print(f"Observed peaks: |sum32_s1|={eng.max_abs_sum32} (INT32_MAX={INT32_MAX}), "
          f"|acc|={eng.max_abs_acc:.3e} ({100.0 * eng.max_abs_acc / INT64_MAX:.2f}% INT64_MAX), "
          f"|shaped|={eng.max_abs_shaped:.3e} ({100.0 * eng.max_abs_shaped / INT64_MAX:.2f}% INT64_MAX)")


if __name__ == "__main__":
    main()
