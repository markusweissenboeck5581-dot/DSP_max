/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#pragma once
#define PICO_ERROR_TIMEOUT (-1)
static inline int getchar_timeout_us(unsigned us) {
    (void)us;
    return PICO_ERROR_TIMEOUT;
}
