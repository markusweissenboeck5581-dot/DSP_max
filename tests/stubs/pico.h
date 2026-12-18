/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* Minimal host stub for RP2350 pico.h so src/fir_filter.c builds natively with UBSan */
#ifndef HOST_STUB_PICO_H
#define HOST_STUB_PICO_H

#ifndef __not_in_flash_func
#define __not_in_flash_func(fn) fn
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#endif /* HOST_STUB_PICO_H */
