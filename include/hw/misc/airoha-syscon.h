/*
 * Airoha AN7581 / EN7581 system controller (syscon-like) register block
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_AIROHA_SYSCON_H
#define HW_MISC_AIROHA_SYSCON_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

struct AirohaWdtState;
struct AirohaEthState;
struct AirohaGswState;
struct AirohaSnfiState;
struct AirohaMsdcState;
struct AirohaI2cState;
struct SerialMM;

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

    /* Optional links used by the SCU variant to apply resets. */
    struct AirohaSysconState *sysctrl;
    struct AirohaWdtState *watchdog;
    struct AirohaEthState *eth;
    struct AirohaGswState *gsw;
    struct AirohaSnfiState *snfi;
    struct AirohaMsdcState *msdc;
    struct AirohaI2cState *i2c[2];
    struct SerialMM *uart;
};

void airoha_syscon_update_bits(AirohaSysconState *s, hwaddr offset,
                               uint32_t mask, uint32_t value);

#endif /* HW_MISC_AIROHA_SYSCON_H */
