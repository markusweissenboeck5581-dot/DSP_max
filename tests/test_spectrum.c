/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include "spectrum.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static float left[SPEC_BARS], right[SPEC_BARS];

static unsigned peak(const float *p) {
    unsigned best = 0;
    for (unsigned i = 0; i < SPEC_BARS; ++i) {
        assert(isfinite(p[i]) && p[i] >= 0 && p[i] <= 1);
        if (p[i] > p[best]) best = i;
    }
    return best;
}

static void tones(unsigned rate, unsigned shift, double a, double b) {
    int32_t l[32], r[32];
    const double scale = (double)(1u << (shift+14));
    const double step = 6.283185307179586 / rate;
    for (unsigned i = 0; i < rate/2; i+=32) {
        for (unsigned j = 0; j < 32; ++j) {
            l[j] = (int32_t)(scale*cos(step*a*(i+j)));
            r[j] = (int32_t)(scale*cos(step*b*(i+j)));
        }
        spectrum_feed(l, r, 32, shift);
    }
    spectrum_read(left, right);
}

int main(void) {
    for (unsigned base = 44100; base <= 48000; base += 3900) {
        for (unsigned multiple = 1; multiple <= 16; multiple *= 2) {
            unsigned rate = base * multiple;
            assert(spectrum_select(SPEC_INPUT, rate, 0));
            assert(!spectrum_select(SPEC_INPUT, rate, 0));
            assert(spectrum_bar(rate, 20) == 0);
            assert(spectrum_bar(rate, rate/2) == SPEC_BARS-1);
            for (unsigned i = 20; i < rate/2; i+=11)
                assert(spectrum_bar(rate, i) <= spectrum_bar(rate, i+11));
            tones(rate, 16, 20, 1000);
            assert(peak(left) == 0 && left[0] > 0.85f);
            unsigned k = spectrum_bar(rate, 1000);
            assert(peak(right)+1 >= k && peak(right) <= k+1 && right[peak(right)] > 0.84f);
            assert(right[0] < 0.1f);
            assert(spectrum_select(SPEC_OUTPUT, rate, 0));
            spectrum_read(left, right);
            assert(left[peak(left)] == 0 && right[peak(right)] == 0);
            tones(rate, 8, rate/4, 20);
            assert(peak(right) == 0 && right[0] > 0.85f);
            assert(peak(left) == spectrum_bar(rate, rate/4));
            assert(left[0] < 0.01f);
            assert(spectrum_select(SPEC_OUTPUT, rate, 1));
            tones(rate, 8, rate/2, 0);
            assert(peak(left) == SPEC_BARS-1 && left[SPEC_BARS-1] > 0.88f);
            assert(right[peak(right)] < 0.01f);
            assert(spectrum_select(SPEC_OFF, 0, 0));
            spectrum_read(left, right);
            assert(left[peak(left)] == 0 && right[peak(right)] == 0);
        }
    }
    puts("PASS: stereo 20 Hz..Nyquist, 10 sample rates, DC, isolation, tap and rate changes");
}
