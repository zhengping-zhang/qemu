/*
 * Airoha AN7581 / EN7581 integrated Ethernet switch (GSW)
 *
 * The switch has four internal Gigabit PHYs (MDIO addresses 9..12,
 * switch ports 1..4) and is connected to the SoC frame engine through
 * switch port 6 (CPU port).  Linux drives it with the stock mt7530-mmio
 * (ID_EN7581) DSA driver.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_AIROHA_GSW_H
#define HW_NET_AIROHA_GSW_H

#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "net/net.h"
#include "qom/object.h"

struct AirohaGswState;
struct AirohaEthState;
struct As21xxxPhyState;

#define TYPE_AIROHA_GSW "airoha-gsw"
OBJECT_DECLARE_SIMPLE_TYPE(AirohaGswState, AIROHA_GSW)

#define TYPE_AIROHA_GSW_PORT "airoha-gsw-port"
OBJECT_DECLARE_SIMPLE_TYPE(AirohaGswPortState, AIROHA_GSW_PORT)

#define AIROHA_GSW_NUM_NIC_PORTS 4
#define AIROHA_GSW_FDB_SIZE      256
#define AIROHA_GSW_PHY_MMD_MAX   64

typedef struct AirohaGswMmdEntry {
    uint32_t addr;
    uint16_t val;
    bool valid;
} AirohaGswMmdEntry;

typedef struct AirohaGswPhyState {
    uint16_t regs[32];
    AirohaGswMmdEntry mmd[AIROHA_GSW_PHY_MMD_MAX];
    unsigned mmd_next;
    uint16_t c45_dev;
    uint16_t c45_reg;
    uint32_t cal_result;
} AirohaGswPhyState;

typedef struct AirohaGswFdbEntry {
    uint8_t mac[6];
    uint16_t vid;
    uint8_t port_mask;
    uint8_t ent_status;
    bool valid;
} AirohaGswFdbEntry;

struct AirohaGswPortState {
    DeviceState parent_obj;

    struct AirohaGswState *gsw;
    int port; /* switch port number, 1..4 */
    NICConf conf;
    NICState *nic;
};

struct AirohaGswState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    struct AirohaEthState *eth;
    struct As21xxxPhyState *as21phy;
    uint16_t ext_c45_reg;

    AirohaGswPortState ports[AIROHA_GSW_NUM_NIC_PORTS];

    uint32_t regs[0x8000 / 4];
    uint32_t phy_iac;

    uint32_t vlan_va1[4096];
    uint32_t vlan_va2[4096];
    uint8_t vlan_valid[4096];

    AirohaGswFdbEntry fdb[AIROHA_GSW_FDB_SIZE];
    unsigned fdb_next;
    int fdb_iter;

    AirohaGswPhyState phy[AIROHA_GSW_NUM_NIC_PORTS];
};

/* Called by the frame engine when it transmits a frame towards GDM1. */
void airoha_gsw_tx_from_cpu(AirohaGswState *s, const uint8_t *buf, size_t len,
                            uint16_t tag);

#endif /* HW_NET_AIROHA_GSW_H */
