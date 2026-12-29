/*
 * Aeonsemi AS21xxx/8831 Clause 45 Ethernet PHY model
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/net/as21xxx-phy.h"
#include "hw/net/airoha-eth.h"
#include "qapi/error.h"
#include "qemu/module.h"

#define PHY_ID_AS21XXX             0x75009410
#define PHY_ID_AS21XXX_FW          0x75009442 /* AS21511JB1, 10G capable */

#define MDIO_MMD_PMAPMD            1
#define MDIO_MMD_PCS               3
#define MDIO_MMD_AN                7
#define MDIO_MMD_VEND1             30

#define MII_PHYSID1                2
#define MII_PHYSID2                3
#define MDIO_DEVS1                 5
#define MDIO_DEVS2                 6
#define MDIO_STAT1                 1
#define MDIO_STAT2                 8
#define MDIO_PMA_EXTABLE           11
#define MDIO_PMA_NG_EXTABLE        21
#define MDIO_AN_CTRL1              0
#define MDIO_AN_STAT1              1
#define MDIO_AN_ADVERTISE          16
#define MDIO_AN_10GBT_CTRL         32

#define MII_BMCR                   0
#define MII_BMSR                   1
#define MII_ANAR                   4
#define MII_ANLPAR                 5
#define MII_CTRL1000               9
#define MII_STAT1000               10

#define MII_BMCR_RESET             0x8000
#define MII_BMCR_ANRESTART         0x0200
#define MII_BMCR_FD                0x0100
#define MII_BMCR_SPEED1000         0x0040
#define MII_BMCR_AUTOEN            0x1000
#define MII_BMSR_LINK_ST           0x0004
#define MII_BMSR_AN_COMP           0x0020

#define MDIO_STAT1_LSTATUS         0x0004
#define MDIO_AN_STAT1_ABLE         0x0008
#define MDIO_AN_STAT1_COMPLETE     0x0020
#define MDIO_AN_CTRL1_ENABLE       0x1000
#define MDIO_AN_CTRL1_RESTART      0x0200

#define MDIO_PMA_STAT2_EXTABLE     0x0200
#define MDIO_PMA_EXTABLE_10GBT     0x0004
#define MDIO_PMA_EXTABLE_1000BT    0x0020
#define MDIO_PMA_EXTABLE_100BTX    0x0080
#define MDIO_PMA_EXTABLE_10BT      0x0100
#define MDIO_PMA_EXTABLE_NBT       0x4000
#define MDIO_PMA_NG_EXTABLE_2_5GBT 0x0001
#define MDIO_PMA_NG_EXTABLE_5GBT   0x0002

#define VEND1_CPU_CTRL             0x000e
#define VEND1_SPEED_STATUS         0x4002
#define VEND1_IPC_CMD              0x5801
#define VEND1_IPC_STS              0x5802
#define VEND1_IPC_DATA(_n)         (0x5808 + (_n))

#define IPC_CMD_PARITY             0x8000
#define IPC_CMD_OPCODE_MASK        0x003f
#define IPC_CMD_NOOP               0x00
#define IPC_CMD_INFO               0x01

#define IPC_STS_PARITY             0x8000
#define IPC_STS_SIZE_SHIFT         10
#define IPC_STS_OPCODE_SHIFT       4
#define IPC_STS_STATUS_MASK        0x000f
#define IPC_STS_READY              0x000f
#define IPC_STS_SUCCESS            0x0004

#define AS21XXX_AN_C22_BASE        0xffe0
#define AS21XXX_DEVS_IN_PACKAGE    (BIT(0) | BIT(1) | BIT(3) | BIT(7))

static bool as21xxx_phy_link_up(As21xxxPhyState *s)
{
    return s->eth && airoha_eth_wan_link_up(s->eth);
}

static uint32_t as21xxx_phy_id(As21xxxPhyState *s)
{
    return s->fw_loaded ? PHY_ID_AS21XXX_FW : PHY_ID_AS21XXX;
}

static void as21xxx_ipc_command(As21xxxPhyState *s, uint16_t cmd)
{
    uint16_t parity = cmd & IPC_CMD_PARITY;
    uint8_t opcode = cmd & IPC_CMD_OPCODE_MASK;
    uint16_t sts = parity;
    int i;

    switch (opcode) {
    case IPC_CMD_NOOP:
        /*
         * The driver uses two parity-0 NOOPs while synchronizing the
         * mailbox (expecting READY/-EINVAL), then a parity-1 NOOP after
         * firmware boot (expecting SUCCESS).
         */
        if (parity) {
            sts |= IPC_STS_SUCCESS;
        } else {
            sts |= IPC_STS_READY;
        }
        sts |= (opcode << IPC_STS_OPCODE_SHIFT);
        break;
    case IPC_CMD_INFO: {
        static const char fw_version[] = "1.0.0";
        uint8_t len = sizeof(fw_version) - 1;

        memset(s->ipc_data, 0, sizeof(s->ipc_data));
        for (i = 0; i < len; i++) {
            s->ipc_data[i / 2] |= (uint8_t)fw_version[i] << ((i & 1) * 8);
        }
        sts |= IPC_STS_SUCCESS |
               (len << IPC_STS_SIZE_SHIFT) |
               (opcode << IPC_STS_OPCODE_SHIFT);
        break;
    }
    default:
        sts |= IPC_STS_SUCCESS | (opcode << IPC_STS_OPCODE_SHIFT);
        break;
    }

    s->ipc_sts = sts;
}

uint16_t as21xxx_phy_c45_read(As21xxxPhyState *s, uint8_t devad,
                              uint16_t reg)
{
    bool link = as21xxx_phy_link_up(s);
    uint32_t phy_id = as21xxx_phy_id(s);

    switch (devad) {
    case MDIO_MMD_PMAPMD:
        if (reg == MDIO_STAT1) {
            return s->pma[reg] | (link ? MDIO_STAT1_LSTATUS : 0);
        }
        if (reg < ARRAY_SIZE(s->pma)) {
            return s->pma[reg];
        }
        return 0;

    case MDIO_MMD_PCS:
        if (reg == MDIO_DEVS1) {
            return AS21XXX_DEVS_IN_PACKAGE;
        }
        if (reg == MDIO_DEVS2) {
            return 0;
        }
        if (reg == MII_PHYSID1) {
            return phy_id >> 16;
        }
        if (reg == MII_PHYSID2) {
            return phy_id & 0xffff;
        }
        return reg < ARRAY_SIZE(s->pcs) ? s->pcs[reg] : 0;

    case MDIO_MMD_AN:
        if (reg >= AS21XXX_AN_C22_BASE &&
            (uint32_t)reg - AS21XXX_AN_C22_BASE <
            ARRAY_SIZE(s->an_c22)) {
            uint32_t idx = reg - AS21XXX_AN_C22_BASE;

            if (idx == MII_BMSR) {
                return (s->an_c22[idx] & ~(MII_BMSR_LINK_ST |
                                           MII_BMSR_AN_COMP)) |
                       (link ? MII_BMSR_LINK_ST | MII_BMSR_AN_COMP : 0);
            }
            if (idx == MII_BMCR) {
                return s->an_c22[idx] &
                       ~(MII_BMCR_RESET | MII_BMCR_ANRESTART);
            }
            if (idx == MII_ANLPAR) {
                return link ? s->an_c22[idx] : 0;
            }
            if (idx == MII_STAT1000) {
                return link ? s->an_c22[idx] : 0;
            }
            return s->an_c22[idx];
        }
        if (reg == MDIO_AN_STAT1) {
            return (s->an[reg] & ~(MDIO_STAT1_LSTATUS |
                                   MDIO_AN_STAT1_COMPLETE)) |
                   (link ? MDIO_STAT1_LSTATUS |
                           MDIO_AN_STAT1_COMPLETE : 0);
        }
        if (reg == MDIO_AN_CTRL1) {
            return s->an[reg] & ~MDIO_AN_CTRL1_RESTART;
        }
        return reg < ARRAY_SIZE(s->an) ? s->an[reg] : 0;

    case MDIO_MMD_VEND1:
        if (reg == VEND1_SPEED_STATUS) {
            return 0x0003; /* VEND1_SPEED_10000 */
        }
        if (reg == VEND1_IPC_STS) {
            return s->ipc_sts;
        }
        if (reg >= VEND1_IPC_DATA(0) && reg <= VEND1_IPC_DATA(7)) {
            return s->ipc_data[reg - VEND1_IPC_DATA(0)];
        }
        return reg < ARRAY_SIZE(s->vend1) ? s->vend1[reg] : 0;

    default:
        if (reg == MII_PHYSID1) {
            return phy_id >> 16;
        }
        if (reg == MII_PHYSID2) {
            return phy_id & 0xffff;
        }
        return 0;
    }
}

void as21xxx_phy_c45_write(As21xxxPhyState *s, uint8_t devad,
                           uint16_t reg, uint16_t val)
{
    switch (devad) {
    case MDIO_MMD_PMAPMD:
        if (reg < ARRAY_SIZE(s->pma)) {
            s->pma[reg] = val;
        }
        break;

    case MDIO_MMD_PCS:
        if (reg < ARRAY_SIZE(s->pcs) && reg != MDIO_DEVS1 &&
            reg != MDIO_DEVS2 && reg != MII_PHYSID1 &&
            reg != MII_PHYSID2) {
            s->pcs[reg] = val;
        }
        break;

    case MDIO_MMD_AN:
        if (reg >= AS21XXX_AN_C22_BASE &&
            (uint32_t)reg - AS21XXX_AN_C22_BASE <
            ARRAY_SIZE(s->an_c22)) {
            uint32_t idx = reg - AS21XXX_AN_C22_BASE;

            if (idx == MII_BMCR) {
                val &= ~(MII_BMCR_RESET | MII_BMCR_ANRESTART);
            }
            s->an_c22[idx] = val;
        } else if (reg < ARRAY_SIZE(s->an)) {
            if (reg == MDIO_AN_CTRL1) {
                val &= ~MDIO_AN_CTRL1_RESTART;
            }
            s->an[reg] = val;
        }
        break;

    case MDIO_MMD_VEND1:
        if (reg == VEND1_IPC_CMD) {
            as21xxx_ipc_command(s, val);
            return;
        }
        if (reg >= VEND1_IPC_DATA(0) && reg <= VEND1_IPC_DATA(7)) {
            s->ipc_data[reg - VEND1_IPC_DATA(0)] = val;
            return;
        }
        if (reg < ARRAY_SIZE(s->vend1)) {
            s->vend1[reg] = val;
            if (reg == VEND1_CPU_CTRL && (val & 0x1f) == 0x1) {
                s->fw_loaded = true;
            }
        }
        break;

    default:
        break;
    }
}

uint16_t as21xxx_phy_c22_read(As21xxxPhyState *s, uint8_t reg)
{
    bool link = as21xxx_phy_link_up(s);
    uint32_t phy_id = as21xxx_phy_id(s);

    reg &= 0x1f;
    switch (reg) {
    case MII_BMSR:
        return (s->c22[reg] & ~(MII_BMSR_LINK_ST | MII_BMSR_AN_COMP)) |
               (link ? MII_BMSR_LINK_ST | MII_BMSR_AN_COMP : 0);
    case MII_PHYSID1:
        return phy_id >> 16;
    case MII_PHYSID2:
        return phy_id & 0xffff;
    case MII_ANLPAR:
    case MII_STAT1000:
        return link ? s->c22[reg] : 0;
    default:
        return s->c22[reg];
    }
}

void as21xxx_phy_c22_write(As21xxxPhyState *s, uint8_t reg, uint16_t val)
{
    reg &= 0x1f;
    if (reg == MII_BMCR) {
        val &= ~(MII_BMCR_RESET | MII_BMCR_ANRESTART);
    }
    s->c22[reg] = val;
}

static void as21xxx_phy_reset(DeviceState *dev)
{
    As21xxxPhyState *s = AS21XXX_PHY(dev);

    memset(s->pma, 0, sizeof(s->pma));
    memset(s->pcs, 0, sizeof(s->pcs));
    memset(s->an, 0, sizeof(s->an));
    memset(s->an_c22, 0, sizeof(s->an_c22));
    memset(s->c22, 0, sizeof(s->c22));
    memset(s->vend1, 0, sizeof(s->vend1));
    memset(s->ipc_data, 0, sizeof(s->ipc_data));
    s->ipc_sts = 0;
    s->fw_loaded = false;

    /* PMA/PMD abilities: 10GBASE-T, 1000BASE-T, 100BASE-TX, 10BASE-T. */
    s->pma[MDIO_STAT2] = MDIO_PMA_STAT2_EXTABLE;
    s->pma[MDIO_PMA_EXTABLE] = MDIO_PMA_EXTABLE_10GBT |
                               MDIO_PMA_EXTABLE_1000BT |
                               MDIO_PMA_EXTABLE_100BTX |
                               MDIO_PMA_EXTABLE_10BT |
                               MDIO_PMA_EXTABLE_NBT;
    s->pma[MDIO_PMA_NG_EXTABLE] = MDIO_PMA_NG_EXTABLE_2_5GBT |
                                  MDIO_PMA_NG_EXTABLE_5GBT;

    /* AN MMD and mapped C22 registers. */
    s->an[MDIO_AN_CTRL1] = MDIO_AN_CTRL1_ENABLE;
    s->an[MDIO_AN_STAT1] = MDIO_AN_STAT1_ABLE;
    s->an[MDIO_AN_ADVERTISE] = 0x01e1;
    s->an[MDIO_AN_10GBT_CTRL] = 0x1080;

    s->an_c22[MII_BMCR] = MII_BMCR_AUTOEN | MII_BMCR_FD |
                          MII_BMCR_SPEED1000;
    s->an_c22[MII_BMSR] = 0x782d;
    s->an_c22[MII_ANAR] = 0x01e1;
    s->an_c22[MII_ANLPAR] = 0x45e1;
    s->an_c22[MII_CTRL1000] = 0x0300;
    s->an_c22[MII_STAT1000] = 0x0800;

    s->c22[MII_BMCR] = MII_BMCR_AUTOEN | MII_BMCR_FD | MII_BMCR_SPEED1000;
    s->c22[MII_BMSR] = 0x782d;
    s->c22[MII_ANAR] = 0x01e1;
    s->c22[MII_ANLPAR] = 0x45e1;
    s->c22[MII_CTRL1000] = 0x0300;
    s->c22[MII_STAT1000] = 0x0800;
}

static void as21xxx_phy_realize(DeviceState *dev, Error **errp)
{
    as21xxx_phy_reset(dev);
}

static void as21xxx_phy_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = as21xxx_phy_realize;
    device_class_set_legacy_reset(dc, as21xxx_phy_reset);
    dc->desc = "Aeonsemi AS21xxx/8831 Ethernet PHY";
}

static const TypeInfo as21xxx_phy_types[] = {
    {
        .name          = TYPE_AS21XXX_PHY,
        .parent        = TYPE_DEVICE,
        .instance_size = sizeof(As21xxxPhyState),
        .class_init    = as21xxx_phy_class_init,
    },
};

DEFINE_TYPES(as21xxx_phy_types)
