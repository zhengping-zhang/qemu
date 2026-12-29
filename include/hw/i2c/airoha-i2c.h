/*
 * Airoha AN7581 / EN7581 I2C master controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_I2C_AIROHA_I2C_H
#define HW_I2C_AIROHA_I2C_H

#include "hw/core/sysbus.h"
#include "hw/i2c/i2c.h"
#include "qom/object.h"

#define TYPE_AIROHA_I2C "airoha-i2c"
OBJECT_DECLARE_SIMPLE_TYPE(AirohaI2cState, AIROHA_I2C)

#define AIROHA_I2C_MMIO_SIZE 0x100

struct AirohaI2cState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    I2CBus *bus;
    uint8_t regs[AIROHA_I2C_MMIO_SIZE];

    bool transfer_active;
    bool need_addr;
    bool read_dir;
};

#endif /* HW_I2C_AIROHA_I2C_H */
