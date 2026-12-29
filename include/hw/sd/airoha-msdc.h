/*
 * Airoha AN7581 / EN7581 MSDC SD/MMC host controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_SD_AIROHA_MSDC_H
#define HW_SD_AIROHA_MSDC_H

#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/sd/sd.h"
#include "qom/object.h"

#define TYPE_AIROHA_MSDC "airoha-msdc"
OBJECT_DECLARE_SIMPLE_TYPE(AirohaMsdcState, AIROHA_MSDC)

#define AIROHA_MSDC_MMIO_SIZE 0x1000
#define AIROHA_MSDC_TOP_SIZE  0x1000
#define AIROHA_MSDC_NREGS     (AIROHA_MSDC_MMIO_SIZE / 4)
#define AIROHA_MSDC_TOP_NREGS (AIROHA_MSDC_TOP_SIZE / 4)

struct AirohaMsdcState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    MemoryRegion top_iomem;
    qemu_irq irq;
    SDBus sdbus;

    uint32_t regs[AIROHA_MSDC_NREGS];
    uint32_t top_regs[AIROHA_MSDC_TOP_NREGS];
    uint32_t xfer_left;
    bool xfer_write;
    bool auto_stop;
};

#endif /* HW_SD_AIROHA_MSDC_H */
