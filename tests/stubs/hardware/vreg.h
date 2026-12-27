/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* Minimal host stub for hardware/vreg.h required by src/dspmax_config.h */
#ifndef HOST_STUB_HARDWARE_VREG_H
#define HOST_STUB_HARDWARE_VREG_H

enum vreg_voltage {
    VREG_VOLTAGE_1_10 = 11,
    VREG_VOLTAGE_1_15 = 12,
    VREG_VOLTAGE_1_20 = 13,
    VREG_VOLTAGE_1_25 = 14,
    VREG_VOLTAGE_1_30 = 15,
    VREG_VOLTAGE_1_50 = 18
};

#endif /* HOST_STUB_HARDWARE_VREG_H */
