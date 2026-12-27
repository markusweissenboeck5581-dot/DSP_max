/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include "dspmax_config.h"
#include <assert.h>

int main(void) {
    assert(dspmax_period_44_q8(381000000u) == 1080u * 256u);
    assert(dspmax_period_44_q8(DSPMAX_FB_SYS_CLOCK_HZ) == 0u);
    assert(dspmax_period_44_q8(432000000u) == 0u);
    const uint32_t period = dspmax_period_44_q8(512000000u);
    assert(period == 371520u);
    const unsigned cycles[] = {32, 40, 60, 64};
    for (unsigned i = 0; i < 4; ++i) {
        for (unsigned scale = 1; scale <= 8; scale *= 2) {
            unsigned div = period * scale / cycles[i];
            assert(div * cycles[i] == 64u * (period / 64u) * scale);
        }
    }
    const double rate = 512000000.0 * 256 / period / 8;
    assert(rate > 44099.913 && rate < 44099.914);
    return 0;
}
