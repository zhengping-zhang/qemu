/*
 * Airoha AN7581 / EN7581 Ethernet PCS / SerDes register model
 *
 * Provides the register windows consumed by the stock Linux
 * pcs-airoha an7581 driver and derives the minimal USXGMII/HSGMII
 * link status from the associated frame-engine WAN port.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_AIROHA_PCS_H
#define HW_NET_AIROHA_PCS_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

struct AirohaEthState;

#define TYPE_AIROHA_PCS "airoha-pcs"
OBJECT_DECLARE_SIMPLE_TYPE(AirohaPcsState, AIROHA_PCS)

#define AIROHA_PCS_MAC_SIZE   0x1000
#define AIROHA_PCS_ANA_SIZE   0xc000

struct AirohaPcsState {
    SysBusDevice parent_obj;

    MemoryRegion mac_iomem;
    MemoryRegion ana_iomem;
    uint32_t mac_regs[AIROHA_PCS_MAC_SIZE / 4];
    uint32_t ana_regs[AIROHA_PCS_ANA_SIZE / 4];

    struct AirohaEthState *eth;
};

#endif /* HW_NET_AIROHA_PCS_H */
