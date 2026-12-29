/*
 * Airoha AN7581 / EN7581 SPI-NAND flash interface (SNFI) controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_SSI_AIROHA_SNFI_H
#define HW_SSI_AIROHA_SNFI_H

#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/ssi/ssi.h"
#include "qom/object.h"

#define TYPE_AIROHA_SNFI "airoha-snfi"
OBJECT_DECLARE_SIMPLE_TYPE(AirohaSnfiState, AIROHA_SNFI)

#define AIROHA_SNFI_CTRL_SIZE 0x140
/*
 * The AN7581 DTS describes only 0x160 bytes for the NFI window, while the
 * hardware block spans the whole 4KiB page (the driver accesses up to
 * offset 0x55c).  Linux ioremaps at page granularity, so map the full page.
 */
#define AIROHA_SNFI_NFI_SIZE  0x1000
#define AIROHA_SNFI_RX_FIFO_SIZE 512

struct AirohaSnfiState {
    SysBusDevice parent_obj;

    MemoryRegion ctrl_iomem;
    MemoryRegion nfi_iomem;
    SSIBus *spi;
    qemu_irq cs;

    uint8_t ctrl_regs[AIROHA_SNFI_CTRL_SIZE];
    uint8_t nfi_regs[AIROHA_SNFI_NFI_SIZE];

    bool cs_active;
    uint32_t tx_left;
    uint8_t rx_fifo[AIROHA_SNFI_RX_FIFO_SIZE];
    uint32_t rx_len;
    uint32_t rx_pos;
};

#endif /* HW_SSI_AIROHA_SNFI_H */
