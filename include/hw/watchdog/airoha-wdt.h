/*
 * Airoha AN7581 / EN7581 watchdog timer
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_WATCHDOG_AIROHA_WDT_H
#define HW_WATCHDOG_AIROHA_WDT_H

#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

struct AirohaSysconState;

#define TYPE_AIROHA_WDT "airoha-wdt"
OBJECT_DECLARE_SIMPLE_TYPE(AirohaWdtState, AIROHA_WDT)

struct AirohaWdtState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer;
    QEMUTimer *threshold_timer;

    struct AirohaSysconState *scu;
    struct AirohaSysconState *chip_scu;

    uint32_t ctrl;
    uint32_t load;
    uint32_t cur;
    uint32_t threshold;
    uint32_t reload;
    uint32_t start_count;
    uint64_t tick_freq;
    int64_t start_ns;
};

void airoha_wdt_clock_changed(AirohaWdtState *s);

#endif /* HW_WATCHDOG_AIROHA_WDT_H */
