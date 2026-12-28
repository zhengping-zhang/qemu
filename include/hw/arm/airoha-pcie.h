/*
 * Airoha AN7581 / EN7581 PCIe Gen3 host and PCIe PHY models
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_AIROHA_PCIE_H
#define HW_ARM_AIROHA_PCIE_H

#include "hw/core/irq.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/pci_host.h"
#include "qom/object.h"

#define TYPE_AIROHA_PCIE "airoha-pcie"
OBJECT_DECLARE_SIMPLE_TYPE(AirohaPcieState, AIROHA_PCIE)

#define TYPE_AIROHA_PCIE_PHY "airoha-pcie-phy"
OBJECT_DECLARE_SIMPLE_TYPE(AirohaPciePhyState, AIROHA_PCIE_PHY)

#define TYPE_AIROHA_PCIE_DEV "airoha-pcie-dev"
OBJECT_DECLARE_SIMPLE_TYPE(AirohaPcieDevState, AIROHA_PCIE_DEV)

#define AIROHA_PCIE_REG_SIZE        0x2000
#define AIROHA_PCIE_MSI_SETS        8
#define AIROHA_PCIE_PHY_BLOCK_SIZE  0x1000

typedef enum AirohaPciePhyBlockId {
    AIROHA_PCIE_PHY_CSR2L,
    AIROHA_PCIE_PHY_PMA0,
    AIROHA_PCIE_PHY_PMA1,
    AIROHA_PCIE_PHY_P0_DTIME,
    AIROHA_PCIE_PHY_P1_DTIME,
    AIROHA_PCIE_PHY_RX_AEQ,
    AIROHA_PCIE_PHY_NUM_BLOCKS,
} AirohaPciePhyBlockId;

struct AirohaPciePhyState;

typedef struct AirohaPciePhyBlock {
    struct AirohaPciePhyState *phy;
    AirohaPciePhyBlockId id;
    uint32_t regs[AIROHA_PCIE_PHY_BLOCK_SIZE / 4];
} AirohaPciePhyBlock;

struct AirohaPciePhyState {
    SysBusDevice parent_obj;

    MemoryRegion iomem[AIROHA_PCIE_PHY_NUM_BLOCKS];
    AirohaPciePhyBlock blocks[AIROHA_PCIE_PHY_NUM_BLOCKS];
    bool initialized;
};

struct AirohaPcieState {
    PCIHostState parent_obj;

    MemoryRegion regs;
    MemoryRegion mem;
    MemoryRegion io;
    MemoryRegion mem_win;
    qemu_irq irq;

    uint32_t r[AIROHA_PCIE_REG_SIZE / 4];
    uint32_t intx;
    uint32_t msi_status[AIROHA_PCIE_MSI_SETS];
    PCIDevice *root;
    AirohaPciePhyState *phy;

    char *card;
    char *bus_path;
    uint64_t mem_base;
    uint64_t mem_size;
    uint8_t chassis;
    uint16_t slot;
};

struct AirohaPcieDevState {
    PCIDevice parent_obj;
};

#endif /* HW_ARM_AIROHA_PCIE_H */
