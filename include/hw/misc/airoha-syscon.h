/*
 * Airoha AN7581 / EN7581 system controller (syscon-like) register block
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_AIROHA_SYSCON_H
#define HW_MISC_AIROHA_SYSCON_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_AIROHA_SYSCON "airoha-syscon"
OBJECT_DECLARE_SIMPLE_TYPE(AirohaSysconState, AIROHA_SYSCON)

typedef enum AirohaSysconVariant {
    /* clock-controller@1fb00000: SCU clock gate / reset control */
    AIROHA_SYSCON_SCU,
    /* syscon@1fa20000: chip SCU, clock dividers and pinctrl configuration */
    AIROHA_SYSCON_CHIP_SCU,
    /* syscon@1fbe3400: pbus CSR */
    AIROHA_SYSCON_PBUS_CSR,
    /* system-controller@1fbf0200: GPIO/pinctrl/pwm register block */
    AIROHA_SYSCON_SYSCTRL,
} AirohaSysconVariant;

struct AirohaSysconState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t variant;
    uint32_t size;
    uint8_t *regs;
};

#endif /* HW_MISC_AIROHA_SYSCON_H */
