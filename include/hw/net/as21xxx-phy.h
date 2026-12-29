/*
 * Aeonsemi AS21xxx/8831 Clause 45 Ethernet PHY model
 *
 * Models the register interface required by the stock Linux as21xxx
 * driver: C45 package IDs, firmware boot handshake, VEND1 IPC mailbox
 * and link/speed status.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_AS21XXX_PHY_H
#define HW_NET_AS21XXX_PHY_H

#include "hw/core/qdev.h"
#include "qom/object.h"

struct AirohaEthState;

#define TYPE_AS21XXX_PHY "as21xxx-phy"
OBJECT_DECLARE_SIMPLE_TYPE(As21xxxPhyState, AS21XXX_PHY)

#define AS21XXX_MDIO_ADDR        0x1d
#define AS21XXX_VEND1_REGS       0x6000

struct As21xxxPhyState {
    DeviceState parent_obj;

    struct AirohaEthState *eth;

    uint16_t pma[64];
    uint16_t pcs[64];
    uint16_t an[64];
    uint16_t an_c22[32];
    uint16_t c22[32];
    uint16_t vend1[AS21XXX_VEND1_REGS];

    uint16_t ipc_sts;
    uint16_t ipc_data[8];
    bool fw_loaded;
};

uint16_t as21xxx_phy_c45_read(As21xxxPhyState *s, uint8_t devad,
                              uint16_t reg);
void as21xxx_phy_c45_write(As21xxxPhyState *s, uint8_t devad,
                           uint16_t reg, uint16_t val);
uint16_t as21xxx_phy_c22_read(As21xxxPhyState *s, uint8_t reg);
void as21xxx_phy_c22_write(As21xxxPhyState *s, uint8_t reg, uint16_t val);

#endif /* HW_NET_AS21XXX_PHY_H */
