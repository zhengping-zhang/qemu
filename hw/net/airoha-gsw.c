/*
 * Airoha AN7581 / EN7581 integrated Ethernet switch (GSW)
 *
 * Minimal but functional model of the 7-port switch integrated in the
 * EN7581 SoC:
 *   - ports 1..4 have internal GbE PHYs at MDIO addresses 9..12
 *   - port 6 is the CPU port connected to GDM1 (DSA conduit)
 *   - STOCK mt7530-mmio driver (ID_EN7581) register interface
 *   - PHY indirect access (C22 / C45) through MT7531_PHY_IAC
 *   - FDB, VLAN table, port matrix forwarding and MTK special tag
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/net/airoha-gsw.h"
#include "hw/net/airoha-eth.h"
#include "hw/net/as21xxx-phy.h"
#include "hw/net/mii.h"
#include "hw/core/qdev-properties.h"
#include "net/eth.h"
#include "qapi/error.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "system/memory.h"

#define GSW_MMIO_SIZE       0x8000
#define GSW_NUM_PORTS       7
#define GSW_CPU_PORT        6
#define GSW_NIC_FIRST_PORT  1
#define GSW_NIC_LAST_PORT   4

/* Switch global registers */
#define SW_SYS_CTRL         0x7000
#define SYS_CTRL_PHY_RST    BIT(2)
#define SYS_CTRL_SW_RST     BIT(1)
#define SYS_CTRL_REG_RST    BIT(0)

#define SW_SYS_INT_EN       0x7008
#define SW_SYS_INT_STS      0x700c
#define SW_PHY_IAC          0x701c

#define SW_ATA1             0x74
#define SW_ATA2             0x78
#define SW_ATWD             0x7c
#define SW_ATC              0x80
#define SW_TSRA1            0x84
#define SW_TSRA2            0x88
#define SW_ATRD             0x8c

#define ATC_SRCH_END        BIT(14)
#define ATC_SRCH_HIT        BIT(13)
#define ATC_INVALID         BIT(12)

#define SW_VTCR             0x90
#define SW_VAWD1            0x94
#define SW_VAWD2            0x98

#define VTCR_BUSY           BIT(31)
#define VTCR_INVALID        BIT(16)

#define SW_PCR(p)           (0x2004 + (p) * 0x100)
#define SW_PVC(p)           (0x2010 + (p) * 0x100)
#define SW_PPBV1(p)         (0x2014 + (p) * 0x100)
#define SW_PMSR(p)          (0x3008 + (p) * 0x100)
#define SW_CPORT_SPTAG_CFG  0x7c10

/* Per-port MIB counters (mt7530 MT7530_PORT_MIB_COUNTER layout). */
#define SW_MIB_BASE         0x4000
#define SW_MIB_PORT_STRIDE  0x100
#define SW_MIB_CCR          0x4fe0
#define SW_MIB_TX_DROP      0x00
#define SW_MIB_TX_UNICAST   0x08
#define SW_MIB_TX_MULTICAST 0x0c
#define SW_MIB_TX_BROADCAST 0x10
#define SW_MIB_TX_BYTES     0x48
#define SW_MIB_RX_DROP      0x60
#define SW_MIB_RX_UNICAST   0x68
#define SW_MIB_RX_MULTICAST 0x6c
#define SW_MIB_RX_BROADCAST 0x70
#define SW_MIB_RX_CRC_ERR   0x78
#define SW_MIB_RX_BYTES     0xa8

#define ANAR_ADV_MASK       0x0de1

static bool gsw_port_link(AirohaGswState *s, int port)
{
    AirohaGswPortState *p;
    NetClientState *nc;

    if (port < GSW_NIC_FIRST_PORT || port > GSW_NIC_LAST_PORT) {
        return false;
    }
    p = &s->ports[port - GSW_NIC_FIRST_PORT];
    if (!p->nic) {
        return false;
    }
    nc = qemu_get_queue(p->nic);
    return nc && nc->peer && !nc->link_down;
}

/* ------------------------------------------------------------------ */
/* Internal PHY model                                                  */

#define GSW_PHY_MMD_VEND1       30
#define GSW_PHY_AD_CAL_COMP     0x17a
#define GSW_PHY_AD_CAL_CLK      0x17b
#define GSW_PHY_AD_CALIN        0x17c
#define GSW_PHY_DA_CALIN_FLAG   BIT(0)
#define GSW_PHY_DA_CAL_CLK      BIT(0)
#define GSW_PHY_AD_CAL_COMP_OUT BIT(8)

static uint16_t gsw_phy_mmd_get(AirohaGswPhyState *p, uint16_t dev,
                                uint16_t reg)
{
    uint32_t addr = ((uint32_t)(dev & 0x1f) << 16) | reg;
    int i;

    if ((dev & 0x1f) == GSW_PHY_MMD_VEND1) {
        if (reg == GSW_PHY_AD_CAL_CLK) {
            return GSW_PHY_DA_CAL_CLK;
        }
        if (reg == GSW_PHY_AD_CAL_COMP) {
            return (p->cal_result & 1) ? GSW_PHY_AD_CAL_COMP_OUT : 0;
        }
    }

    for (i = 0; i < AIROHA_GSW_PHY_MMD_MAX; i++) {
        if (p->mmd[i].valid && p->mmd[i].addr == addr) {
            return p->mmd[i].val;
        }
    }
    return 0;
}

static void gsw_phy_mmd_set(AirohaGswPhyState *p, uint16_t dev,
                            uint16_t reg, uint16_t val)
{
    uint32_t addr = ((uint32_t)(dev & 0x1f) << 16) | reg;
    int i, free_slot = -1;

    if ((dev & 0x1f) == GSW_PHY_MMD_VEND1 &&
        reg == GSW_PHY_AD_CALIN && (val & GSW_PHY_DA_CALIN_FLAG)) {
        /* Emulate a calibration cycle with an alternating result so the
         * PHY driver's fine-tuning loops converge immediately.
         */
        p->cal_result ^= 1;
    }

    for (i = 0; i < AIROHA_GSW_PHY_MMD_MAX; i++) {
        if (p->mmd[i].valid && p->mmd[i].addr == addr) {
            p->mmd[i].val = val;
            return;
        }
        if (!p->mmd[i].valid && free_slot < 0) {
            free_slot = i;
        }
    }
    if (free_slot < 0) {
        free_slot = p->mmd_next++ % AIROHA_GSW_PHY_MMD_MAX;
    }
    p->mmd[free_slot].addr = addr;
    p->mmd[free_slot].val = val;
    p->mmd[free_slot].valid = true;
}

static void gsw_phy_reset(AirohaGswState *s, int idx)
{
    AirohaGswPhyState *p = &s->phy[idx];

    memset(p->regs, 0, sizeof(p->regs));
    memset(p->mmd, 0, sizeof(p->mmd));
    p->mmd_next = 0;
    p->c45_dev = 0;
    p->c45_reg = 0;
    p->cal_result = 0;

    p->regs[MII_BMCR] = MII_BMCR_AUTOEN | MII_BMCR_FD | MII_BMCR_SPEED1000;
    p->regs[MII_PHYID1] = 0x03a2;
    p->regs[MII_PHYID2] = 0x94c1;
    p->regs[MII_ANAR] = 0x01e1;
    p->regs[MII_ANER] = 0x0001;
    p->regs[MII_CTRL1000] = 0x0300;
}

static uint16_t gsw_phy_c22_read(AirohaGswState *s, int port, int regnum)
{
    AirohaGswPhyState *p = &s->phy[port - GSW_NIC_FIRST_PORT];
    uint16_t bmcr = p->regs[MII_BMCR];
    bool link = gsw_port_link(s, port) &&
                !(bmcr & (MII_BMCR_PDOWN | MII_BMCR_ISOLATE));
    bool aneg = !!(bmcr & MII_BMCR_AUTOEN);

    switch (regnum & 0x1f) {
    case MII_BMCR:
        return bmcr;
    case MII_BMSR: {
        uint16_t v = MII_BMSR_100TX_FD | MII_BMSR_100TX_HD |
                     MII_BMSR_10T_FD | MII_BMSR_10T_HD |
                     MII_BMSR_EXTSTAT | MII_BMSR_AUTONEG |
                     MII_BMSR_MFPS | MII_BMSR_EXTCAP;
        if (link) {
            v |= MII_BMSR_LINK_ST;
            if (aneg) {
                v |= MII_BMSR_AN_COMP;
            }
        }
        return v;
    }
    case MII_PHYID1:
        return 0x03a2;
    case MII_PHYID2:
        return 0x94c1;
    case MII_ANAR:
        return p->regs[MII_ANAR];
    case MII_ANLPAR:
        if (link && aneg) {
            return (p->regs[MII_ANAR] & ANAR_ADV_MASK) | 0x4000;
        }
        return p->regs[MII_ANLPAR];
    case MII_ANER:
        return p->regs[MII_ANER];
    case MII_CTRL1000:
        return p->regs[MII_CTRL1000];
    case MII_STAT1000:
        if (link && aneg) {
            return 0x3000 | ((p->regs[MII_CTRL1000] & 0x0300) << 2);
        }
        return 0;
    case MII_EXTSTAT:
        return 0x3000;
    case MII_MDDACR:
        return p->regs[MII_MDDACR];
    case MII_MDDAADR: {
        uint16_t ctrl = p->regs[MII_MDDACR];
        int fn = (ctrl >> 14) & 3;
        if (fn == 0) {
            return p->regs[MII_MDDAADR];
        }
        uint16_t v = gsw_phy_mmd_get(p, ctrl & 0x1f, p->regs[MII_MDDAADR]);
        if (fn == 2) {
            p->regs[MII_MDDAADR]++;
        }
        return v;
    }
    default:
        return p->regs[regnum & 0x1f];
    }
}

static void gsw_phy_c22_write(AirohaGswState *s, int port, int regnum,
                              uint16_t val)
{
    AirohaGswPhyState *p = &s->phy[port - GSW_NIC_FIRST_PORT];
    int reg = regnum & 0x1f;

    switch (reg) {
    case MII_BMCR:
        /* reset and restart-aneg are self clearing */
        val &= ~(MII_BMCR_RESET | MII_BMCR_ANRESTART);
        p->regs[reg] = val;
        break;
    case MII_MDDAADR: {
        uint16_t ctrl = p->regs[MII_MDDACR];
        int fn = (ctrl >> 14) & 3;
        if (fn == 0) {
            p->regs[MII_MDDAADR] = val;
        } else {
            gsw_phy_mmd_set(p, ctrl & 0x1f, p->regs[MII_MDDAADR], val);
            if (fn == 3) {
                p->regs[MII_MDDAADR]++;
            }
        }
        break;
    }
    default:
        p->regs[reg] = val;
        break;
    }
}

static void gsw_phy_iac_write(AirohaGswState *s, uint32_t val)
{
    uint32_t out = val & ~BIT(31);
    int st = (val >> 16) & 3;
    int cmd = (val >> 18) & 3;
    int phy = (val >> 20) & 0x1f;
    int reg = (val >> 25) & 0x1f;
    uint16_t data = val & 0xffff;

    if (!(val & BIT(31))) {
        s->phy_iac = val;
        return;
    }

    if (st == 1) {
        /* Clause 22 */
        if (phy == AS21XXX_MDIO_ADDR && s->as21phy) {
            if (cmd == 1) {
                as21xxx_phy_c22_write(s->as21phy, reg, data);
            } else if (cmd == 2) {
                out = (out & ~0xffff) |
                      as21xxx_phy_c22_read(s->as21phy, reg);
            } else {
                out = (out & ~0xffff) | 0xffff;
            }
        } else if (phy >= 9 && phy <= 12) {
            int port = phy - 8;
            if (cmd == 1) {
                gsw_phy_c22_write(s, port, reg, data);
            } else if (cmd == 2) {
                out = (out & ~0xffff) |
                      gsw_phy_c22_read(s, port, reg);
            } else {
                out = (out & ~0xffff) | 0xffff;
            }
        } else if (cmd == 2) {
            out = (out & ~0xffff) | 0xffff;
        }
    } else if (st == 0) {
        /* Clause 45 */
        if (phy == AS21XXX_MDIO_ADDR && s->as21phy) {
            uint8_t devad = (val >> 25) & 0x1f;

            switch (cmd) {
            case 0:
                s->ext_c45_reg = data;
                break;
            case 1:
                as21xxx_phy_c45_write(s->as21phy, devad,
                                      s->ext_c45_reg, data);
                break;
            case 2:
                out = (out & ~0xffff) |
                      as21xxx_phy_c45_read(s->as21phy, devad,
                                           s->ext_c45_reg);
                break;
            default:
                out = (out & ~0xffff) | 0xffff;
                break;
            }
        } else if (phy >= 9 && phy <= 12) {
            int port = phy - 8;
            AirohaGswPhyState *p = &s->phy[port - GSW_NIC_FIRST_PORT];

            switch (cmd) {
            case 0:
                p->c45_dev = (val >> 25) & 0x1f;
                p->c45_reg = data;
                break;
            case 1:
                gsw_phy_mmd_set(p, (val >> 25) & 0x1f, p->c45_reg, data);
                break;
            case 2:
                out = (out & ~0xffff) |
                      gsw_phy_mmd_get(p, (val >> 25) & 0x1f, p->c45_reg);
                break;
            default:
                out = (out & ~0xffff) | 0xffff;
                break;
            }
        } else if (cmd == 2) {
            out = (out & ~0xffff) | 0xffff;
        }
    }

    s->phy_iac = out;
}

/* ------------------------------------------------------------------ */
/* FDB and VLAN tables                                                 */

static AirohaGswFdbEntry *gsw_fdb_lookup(AirohaGswState *s,
                                         const uint8_t *mac, uint16_t vid)
{
    AirohaGswFdbEntry *fallback = NULL;
    int i;

    if (mac[0] & 1) {
        return NULL;
    }
    for (i = 0; i < AIROHA_GSW_FDB_SIZE; i++) {
        AirohaGswFdbEntry *e = &s->fdb[i];
        if (!e->valid || memcmp(e->mac, mac, 6)) {
            continue;
        }
        if (e->vid == vid) {
            return e;
        }
        if (!fallback) {
            fallback = e;
        }
    }
    return fallback;
}

static void gsw_fdb_flush(AirohaGswState *s)
{
    memset(s->fdb, 0, sizeof(s->fdb));
    s->fdb_next = 0;
    s->fdb_iter = -1;
}

static void gsw_fdb_learn(AirohaGswState *s, const uint8_t *mac,
                          uint16_t vid, int port)
{
    AirohaGswFdbEntry *e;
    int i, free_slot = -1;

    if (mac[0] & 1) {
        return;
    }
    for (i = 0; i < AIROHA_GSW_FDB_SIZE; i++) {
        e = &s->fdb[i];
        if (e->valid && e->vid == vid && !memcmp(e->mac, mac, 6)) {
            if (e->ent_status != 3) {
                e->port_mask = BIT(port);
            }
            return;
        }
        if (!e->valid && free_slot < 0) {
            free_slot = i;
        }
    }
    if (free_slot < 0) {
        free_slot = s->fdb_next++ % AIROHA_GSW_FDB_SIZE;
    }
    e = &s->fdb[free_slot];
    memcpy(e->mac, mac, 6);
    e->vid = vid;
    e->port_mask = BIT(port);
    e->ent_status = 0;
    e->valid = true;
}

static void gsw_fdb_fill_dump(AirohaGswState *s, AirohaGswFdbEntry *e)
{
    s->regs[SW_TSRA1 / 4] = ((uint32_t)e->mac[0] << 24) |
                            ((uint32_t)e->mac[1] << 16) |
                            ((uint32_t)e->mac[2] << 8) |
                            (uint32_t)e->mac[3];
    s->regs[SW_TSRA2 / 4] = ((uint32_t)e->mac[4] << 24) |
                            ((uint32_t)e->mac[5] << 16) |
                            (e->vid & 0xfff);
    s->regs[SW_ATRD / 4] = ((uint32_t)e->port_mask << 4) |
                           (e->ent_status & 3);
}

static int gsw_fdb_next_valid(AirohaGswState *s, int after)
{
    int i;

    for (i = after + 1; i < AIROHA_GSW_FDB_SIZE; i++) {
        if (s->fdb[i].valid) {
            return i;
        }
    }
    return -1;
}

static void gsw_atc_cmd(AirohaGswState *s, uint32_t val)
{
    uint32_t cmd = val & 0x7;
    uint32_t resp = val & ~BIT(15);
    int i;

    switch (cmd) {
    case 0: { /* read */
        uint32_t ata1 = s->regs[SW_ATA1 / 4];
        uint32_t ata2 = s->regs[SW_ATA2 / 4];
        uint8_t mac[6] = {
            ata1 >> 24, ata1 >> 16, ata1 >> 8, ata1,
            ata2 >> 24, ata2 >> 16,
        };
        uint16_t vid = ata2 & 0xfff;
        AirohaGswFdbEntry *e = NULL;

        for (i = 0; i < AIROHA_GSW_FDB_SIZE; i++) {
            if (s->fdb[i].valid && s->fdb[i].vid == vid &&
                !memcmp(s->fdb[i].mac, mac, 6)) {
                e = &s->fdb[i];
                break;
            }
        }
        if (e) {
            gsw_fdb_fill_dump(s, e);
        } else {
            resp |= ATC_INVALID;
        }
        break;
    }
    case 1: { /* write */
        uint32_t ata1 = s->regs[SW_ATA1 / 4];
        uint32_t ata2 = s->regs[SW_ATA2 / 4];
        uint32_t atwd = s->regs[SW_ATWD / 4];
        uint8_t mac[6] = {
            ata1 >> 24, ata1 >> 16, ata1 >> 8, ata1,
            ata2 >> 24, ata2 >> 16,
        };
        uint16_t vid = ata2 & 0xfff;
        uint8_t port_mask = (atwd >> 4) & 0xff;
        uint8_t ent_status = (atwd >> 2) & 3;
        AirohaGswFdbEntry *found = NULL;
        int free_slot = -1;

        for (i = 0; i < AIROHA_GSW_FDB_SIZE; i++) {
            AirohaGswFdbEntry *e = &s->fdb[i];
            if (e->valid && e->vid == vid && !memcmp(e->mac, mac, 6)) {
                found = e;
                break;
            }
            if (!e->valid && free_slot < 0) {
                free_slot = i;
            }
        }
        if (ent_status == 0) { /* STATIC_EMP: delete */
            if (found) {
                found->valid = false;
            }
        } else {
            AirohaGswFdbEntry *e;
            if (found) {
                e = found;
            } else {
                if (free_slot < 0) {
                    free_slot = s->fdb_next++ % AIROHA_GSW_FDB_SIZE;
                }
                e = &s->fdb[free_slot];
                memset(e, 0, sizeof(*e));
            }
            memcpy(e->mac, mac, 6);
            e->vid = vid;
            e->port_mask = port_mask;
            e->ent_status = ent_status;
            e->valid = true;
        }
        break;
    }
    case 2: /* flush */
        gsw_fdb_flush(s);
        break;
    case 4: /* start search */
    case 5: { /* next */
        int idx = gsw_fdb_next_valid(s, cmd == 4 ? -1 : s->fdb_iter);
        if (idx < 0) {
            s->fdb_iter = -1;
            resp |= ATC_SRCH_END;
        } else {
            s->fdb_iter = idx;
            gsw_fdb_fill_dump(s, &s->fdb[idx]);
            resp |= ATC_SRCH_HIT;
            if (gsw_fdb_next_valid(s, idx) < 0) {
                resp |= ATC_SRCH_END;
            }
        }
        break;
    }
    default:
        break;
    }
    s->regs[SW_ATC / 4] = resp;
}

static void gsw_vlan_cmd(AirohaGswState *s, uint32_t val)
{
    uint16_t vid = val & 0xfff;
    uint32_t func = (val >> 12) & 0xf;
    uint32_t resp = val & ~VTCR_BUSY;

    switch (func) {
    case 0: /* read */
        if (s->vlan_valid[vid]) {
            s->regs[SW_VAWD1 / 4] = s->vlan_va1[vid];
            s->regs[SW_VAWD2 / 4] = s->vlan_va2[vid];
        } else {
            s->regs[SW_VAWD1 / 4] = 0;
            s->regs[SW_VAWD2 / 4] = 0;
            resp |= VTCR_INVALID;
        }
        break;
    case 1: /* write */
        s->vlan_va1[vid] = s->regs[SW_VAWD1 / 4];
        s->vlan_va2[vid] = s->regs[SW_VAWD2 / 4];
        s->vlan_valid[vid] = !!(s->vlan_va1[vid] & BIT(0));
        break;
    case 2: /* invalidate */
        s->vlan_va1[vid] = 0;
        s->vlan_va2[vid] = 0;
        s->vlan_valid[vid] = false;
        break;
    default:
        break;
    }
    s->regs[SW_VTCR / 4] = resp;
}

/* ------------------------------------------------------------------ */
/* Forwarding and MIB counters                                         */

static void gsw_mib_add32(AirohaGswState *s, int port, hwaddr offset,
                          uint32_t delta)
{
    hwaddr addr = SW_MIB_BASE + port * SW_MIB_PORT_STRIDE + offset;

    if (!(s->regs[SW_MIB_CCR / 4] & BIT(31))) {
        return;
    }
    s->regs[addr / 4] += delta;
}

static void gsw_mib_add64(AirohaGswState *s, int port, hwaddr offset,
                          uint64_t delta)
{
    hwaddr addr = SW_MIB_BASE + port * SW_MIB_PORT_STRIDE + offset;
    uint64_t val = ((uint64_t)s->regs[addr / 4 + 1] << 32) |
                   s->regs[addr / 4];

    if (!(s->regs[SW_MIB_CCR / 4] & BIT(31))) {
        return;
    }
    val += delta;
    s->regs[addr / 4] = (uint32_t)val;
    s->regs[addr / 4 + 1] = (uint32_t)(val >> 32);
}

static bool gsw_is_broadcast(const uint8_t *buf)
{
    for (int i = 0; i < 6; i++) {
        if (buf[i] != 0xff) {
            return false;
        }
    }
    return true;
}

static void gsw_mib_count(AirohaGswState *s, int port, bool tx,
                          const uint8_t *buf, size_t len)
{
    hwaddr offset;

    if (len < 6) {
        return;
    }
    if (gsw_is_broadcast(buf)) {
        offset = tx ? SW_MIB_TX_BROADCAST : SW_MIB_RX_BROADCAST;
    } else if (buf[0] & 1) {
        offset = tx ? SW_MIB_TX_MULTICAST : SW_MIB_RX_MULTICAST;
    } else {
        offset = tx ? SW_MIB_TX_UNICAST : SW_MIB_RX_UNICAST;
    }
    gsw_mib_add32(s, port, offset, 1);
    if (s->regs[SW_MIB_CCR / 4] & BIT(tx ? 5 : 7)) {
        gsw_mib_add64(s, port, tx ? SW_MIB_TX_BYTES : SW_MIB_RX_BYTES, len);
    }
}

static void gsw_send_user(AirohaGswState *s, int port,
                          const uint8_t *buf, size_t len)
{
    AirohaGswPortState *p;
    NetClientState *nc;

    if (port < GSW_NIC_FIRST_PORT || port > GSW_NIC_LAST_PORT) {
        return;
    }
    p = &s->ports[port - GSW_NIC_FIRST_PORT];
    if (!p->nic) {
        gsw_mib_add32(s, port, SW_MIB_TX_DROP, 1);
        return;
    }
    nc = qemu_get_queue(p->nic);
    if (!nc->peer || nc->link_down) {
        gsw_mib_add32(s, port, SW_MIB_TX_DROP, 1);
        return;
    }
    gsw_mib_count(s, port, true, buf, len);
    qemu_send_packet(nc, buf, len);
}

static void gsw_send_cpu(AirohaGswState *s, int src_port,
                         const uint8_t *buf, size_t len)
{
    bool stag;
    uint8_t *f;

    if (!s->eth || len < 14) {
        return;
    }
    stag = (s->regs[SW_CPORT_SPTAG_CFG / 4] & BIT(1)) ||
           (s->regs[SW_PVC(GSW_CPU_PORT) / 4] & BIT(5));
    if (!stag) {
        airoha_eth_receive_frame(s->eth, buf, len);
        return;
    }

    f = g_malloc(len + 4);
    memcpy(f, buf, 12);
    f[12] = 0;
    f[13] = src_port & 7;
    f[14] = 0;
    f[15] = 0;
    memcpy(f + 16, buf + 12, len - 12);
    airoha_eth_receive_frame(s->eth, f, len + 4);
    g_free(f);
}

static uint8_t *gsw_vlan_modify(const uint8_t *buf, size_t len,
                                bool tagged, uint16_t vid, bool want_tag,
                                size_t *outlen)
{
    uint8_t *out;

    if (want_tag && !tagged) {
        if (len + 4 > 0xffff) {
            return NULL;
        }
        out = g_malloc(len + 4);
        memcpy(out, buf, 12);
        stw_be_p(out + 12, 0x8100);
        stw_be_p(out + 14, vid & 0xfff);
        memcpy(out + 16, buf + 12, len - 12);
        *outlen = len + 4;
        return out;
    }
    if (!want_tag && tagged) {
        if (len < 18) {
            return NULL;
        }
        out = g_malloc(len - 4);
        memcpy(out, buf, 12);
        memcpy(out + 12, buf + 16, len - 16);
        *outlen = len - 4;
        return out;
    }
    return NULL;
}

static void gsw_deliver(AirohaGswState *s, int src, int dst,
                        const uint8_t *buf, size_t len)
{
    if (dst == GSW_CPU_PORT) {
        gsw_send_cpu(s, src, buf, len);
    } else if (dst >= GSW_NIC_FIRST_PORT && dst <= GSW_NIC_LAST_PORT) {
        gsw_send_user(s, dst, buf, len);
    }
}

static void gsw_forward_from_user(AirohaGswState *s, int src,
                                  const uint8_t *buf, size_t len)
{
    uint32_t pcr = s->regs[SW_PCR(src) / 4];
    bool tagged = false;
    uint16_t vid = 0;
    uint8_t allowed;
    AirohaGswFdbEntry *e;
    int dst;

    if (len < 14) {
        return;
    }
    if ((lduw_be_p(buf + 12) == 0x8100 || lduw_be_p(buf + 12) == 0x88a8) &&
        len >= 18) {
        tagged = true;
        vid = lduw_be_p(buf + 14) & 0xfff;
    }

    gsw_fdb_learn(s, buf + 6, tagged ? vid : 0, src);

    if ((pcr & 3) == 3) {
        /* VLAN-aware port (security mode) */
        uint16_t pvid = s->regs[SW_PPBV1(src) / 4] & 0xfff;
        uint16_t fvid = tagged ? vid : pvid;
        uint32_t va1, va2;
        uint8_t members;

        if (!s->vlan_valid[fvid]) {
            return;
        }
        va1 = s->vlan_va1[fvid];
        va2 = s->vlan_va2[fvid];
        members = (va1 >> 16) & 0xff;
        if (!(members & BIT(src))) {
            return;
        }
        allowed = members & ~BIT(src);
        if (!(buf[0] & 1)) {
            e = gsw_fdb_lookup(s, buf, fvid);
            if (e) {
                allowed &= e->port_mask;
            }
        }
        for (dst = 0; dst < GSW_NUM_PORTS; dst++) {
            uint32_t attr;
            size_t outlen = len;
            uint8_t *out;
            bool want_tag;

            if (!(allowed & BIT(dst))) {
                continue;
            }
            attr = (va2 >> (2 * dst)) & 3;
            want_tag = (attr == 2 || attr == 3);
            if (dst == GSW_CPU_PORT && (attr == 2 || attr == 3)) {
                want_tag = true;
            }
            out = gsw_vlan_modify(buf, len, tagged, fvid, want_tag, &outlen);
            if (out) {
                gsw_deliver(s, src, dst, out, outlen);
                g_free(out);
            } else {
                gsw_deliver(s, src, dst, buf, len);
            }
        }
        return;
    }

    allowed = ((pcr >> 16) & 0x7f) & ~BIT(src);

    if (buf[0] & 1) { /* multicast / broadcast */
        for (dst = 0; dst < GSW_NUM_PORTS; dst++) {
            if (allowed & BIT(dst)) {
                gsw_deliver(s, src, dst, buf, len);
            }
        }
        return;
    }

    e = gsw_fdb_lookup(s, buf, tagged ? vid : 0);
    if (e) {
        uint8_t mask = e->port_mask & allowed;
        for (dst = 0; dst < GSW_NUM_PORTS; dst++) {
            if (mask & BIT(dst)) {
                gsw_deliver(s, src, dst, buf, len);
            }
        }
        return;
    }

    for (dst = 0; dst < GSW_NUM_PORTS; dst++) {
        if (allowed & BIT(dst)) {
            gsw_deliver(s, src, dst, buf, len);
        }
    }
}

static void gsw_receive_user(AirohaGswState *s, int port,
                             const uint8_t *buf, size_t len)
{
    if (device_is_in_reset(DEVICE(s))) {
        return;
    }
    if (port >= GSW_NIC_FIRST_PORT && port <= GSW_NIC_LAST_PORT) {
        gsw_mib_count(s, port, false, buf, len);
    }
    gsw_forward_from_user(s, port, buf, len);
}

void airoha_gsw_tx_from_cpu(AirohaGswState *s, const uint8_t *buf,
                            size_t len, uint16_t tag)
{
    uint32_t pcr;
    uint8_t mask;
    bool tagged = false;
    uint16_t vid = 0;
    int dst;

    if (!s || len < 14 || device_is_in_reset(DEVICE(s))) {
        return;
    }
    if ((lduw_be_p(buf + 12) == 0x8100 || lduw_be_p(buf + 12) == 0x88a8) &&
        len >= 18) {
        tagged = true;
        vid = lduw_be_p(buf + 14) & 0xfff;
    }

    gsw_fdb_learn(s, buf + 6, tagged ? vid : 0, GSW_CPU_PORT);

    mask = tag & 0x3f;
    if (mask) {
        for (dst = GSW_NIC_FIRST_PORT; dst <= GSW_NIC_LAST_PORT; dst++) {
            if (mask & BIT(dst)) {
                gsw_send_user(s, dst, buf, len);
            }
        }
        return;
    }

    pcr = s->regs[SW_PCR(GSW_CPU_PORT) / 4];
    mask = (pcr >> 16) & 0x7f;
    mask &= ~BIT(GSW_CPU_PORT);

    if (!(buf[0] & 1)) {
        AirohaGswFdbEntry *e = gsw_fdb_lookup(s, buf, tagged ? vid : 0);
        if (e) {
            uint8_t m = e->port_mask & mask;
            for (dst = GSW_NIC_FIRST_PORT; dst <= GSW_NIC_LAST_PORT; dst++) {
                if (m & BIT(dst)) {
                    gsw_send_user(s, dst, buf, len);
                }
            }
            return;
        }
    }

    for (dst = GSW_NIC_FIRST_PORT; dst <= GSW_NIC_LAST_PORT; dst++) {
        if (mask & BIT(dst)) {
            gsw_send_user(s, dst, buf, len);
        }
    }
}

/* ------------------------------------------------------------------ */
/* MMIO                                                                */

static void gsw_update_irq(AirohaGswState *s)
{
    uint32_t sts = s->regs[SW_SYS_INT_STS / 4];
    uint32_t en = s->regs[SW_SYS_INT_EN / 4];

    if (s->irq) {
        qemu_set_irq(s->irq, !!(sts & en));
    }
}

static uint64_t gsw_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    AirohaGswState *s = opaque;
    uint32_t v;
    int p;

    if (size != 4 || (addr & 3) || addr + 4 > GSW_MMIO_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-gsw: bad read @0x%" HWADDR_PRIx " size %u\n",
                      addr, size);
        return 0;
    }

    if (addr == SW_PHY_IAC) {
        return s->phy_iac;
    }
    if (addr == SW_ATC) {
        return s->regs[SW_ATC / 4] & ~BIT(15);
    }
    if (addr == SW_VTCR) {
        return s->regs[SW_VTCR / 4] & ~VTCR_BUSY;
    }
    for (p = 0; p < GSW_NUM_PORTS; p++) {
        if (addr == SW_PMSR(p)) {
            bool link = (p == GSW_CPU_PORT) ||
                        (p >= GSW_NIC_FIRST_PORT &&
                         p <= GSW_NIC_LAST_PORT &&
                         gsw_port_link(s, p));
            return link ? 0x0000003b : 0;
        }
    }
    if (addr == 0x7ffc || addr == 0x781c) {
        return 0x75310000;
    }
    v = s->regs[addr / 4];
    return v;
}

static void gsw_mmio_write(void *opaque, hwaddr addr,
                           uint64_t value, unsigned size)
{
    AirohaGswState *s = opaque;
    uint32_t v = value;

    if (device_is_in_reset(DEVICE(s))) {
        return;
    }

    if (size != 4 || (addr & 3) || addr + 4 > GSW_MMIO_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-gsw: bad write @0x%" HWADDR_PRIx
                      " size %u val 0x%" PRIx64 "\n", addr, size, value);
        return;
    }

    switch (addr) {
    case SW_SYS_CTRL:
        if (v & SYS_CTRL_PHY_RST) {
            int i;
            for (i = 0; i < AIROHA_GSW_NUM_NIC_PORTS; i++) {
                gsw_phy_reset(s, i);
            }
        }
        if (v & (SYS_CTRL_SW_RST | SYS_CTRL_REG_RST)) {
            gsw_fdb_flush(s);
        }
        s->regs[addr / 4] = v & ~(SYS_CTRL_SW_RST | SYS_CTRL_REG_RST);
        return;
    case SW_SYS_INT_STS:
        s->regs[addr / 4] &= ~v;
        gsw_update_irq(s);
        return;
    case SW_SYS_INT_EN:
        s->regs[addr / 4] = v;
        gsw_update_irq(s);
        return;
    case SW_PHY_IAC:
        gsw_phy_iac_write(s, v);
        return;
    case SW_ATC:
        gsw_atc_cmd(s, v);
        return;
    case SW_VTCR:
        if (v & VTCR_BUSY) {
            gsw_vlan_cmd(s, v);
        } else {
            s->regs[addr / 4] = v;
        }
        return;
    case SW_MIB_CCR:
        if (!(v & BIT(31))) {
            memset(&s->regs[SW_MIB_BASE / 4], 0,
                   GSW_NUM_PORTS * SW_MIB_PORT_STRIDE);
        } else {
            for (int i = 0; i < GSW_NUM_PORTS; i++) {
                if (v & BIT(16 + i)) {
                    memset(&s->regs[(SW_MIB_BASE +
                                    i * SW_MIB_PORT_STRIDE) / 4],
                           0, SW_MIB_PORT_STRIDE);
                }
            }
        }
        s->regs[addr / 4] = v & ~(0xff << 16);
        return;
    case 0x7ffc:
    case 0x781c:
        /* read-only revision */
        return;
    default:
        break;
    }

    s->regs[addr / 4] = v;
}

static const MemoryRegionOps gsw_mmio_ops = {
    .read = gsw_mmio_read,
    .write = gsw_mmio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false,
    },
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

/* ------------------------------------------------------------------ */
/* NIC ports                                                           */

static ssize_t airoha_gsw_port_receive(NetClientState *nc,
                                       const uint8_t *buf, size_t size)
{
    AirohaGswPortState *p = qemu_get_nic_opaque(nc);

    if (p && p->gsw) {
        gsw_receive_user(p->gsw, p->port, buf, size);
    }
    return size;
}

static NetClientInfo net_airoha_gsw_port_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .receive = airoha_gsw_port_receive,
};

static void airoha_gsw_port_realize(DeviceState *dev, Error **errp)
{
    AirohaGswPortState *p = AIROHA_GSW_PORT(dev);

    if (!p->gsw) {
        error_setg(errp, "airoha-gsw-port: not attached to a switch");
        return;
    }
    qemu_macaddr_default_if_unset(&p->conf.macaddr);
    p->nic = qemu_new_nic(&net_airoha_gsw_port_info, &p->conf,
                          TYPE_AIROHA_GSW_PORT, dev->id,
                          &dev->mem_reentrancy_guard, p);
    qemu_format_nic_info_str(qemu_get_queue(p->nic), p->conf.macaddr.a);
}

static void airoha_gsw_port_unrealize(DeviceState *dev)
{
    AirohaGswPortState *p = AIROHA_GSW_PORT(dev);

    if (p->nic) {
        qemu_del_nic(p->nic);
        p->nic = NULL;
    }
}

static const Property airoha_gsw_port_properties[] = {
    DEFINE_NIC_PROPERTIES(AirohaGswPortState, conf),
};

static void airoha_gsw_port_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = airoha_gsw_port_realize;
    dc->unrealize = airoha_gsw_port_unrealize;
    device_class_set_props(dc, airoha_gsw_port_properties);
    dc->desc = "Airoha AN7581 switch port";
}

/* ------------------------------------------------------------------ */
/* Switch device                                                       */

static void airoha_gsw_reset_state(AirohaGswState *s)
{
    int i;

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[SW_MIB_CCR / 4] = 0x800000f0;
    memset(s->vlan_va1, 0, sizeof(s->vlan_va1));
    memset(s->vlan_va2, 0, sizeof(s->vlan_va2));
    memset(s->vlan_valid, 0, sizeof(s->vlan_valid));
    gsw_fdb_flush(s);
    s->phy_iac = 0;
    s->ext_c45_reg = 0;

    s->regs[0x7ffc / 4] = 0x75310000;
    s->regs[0x781c / 4] = 0x75310000;

    for (i = 0; i < AIROHA_GSW_NUM_NIC_PORTS; i++) {
        gsw_phy_reset(s, i);
    }
    gsw_update_irq(s);
}

static void airoha_gsw_reset(DeviceState *dev)
{
    airoha_gsw_reset_state(AIROHA_GSW(dev));
}

static void airoha_gsw_init(Object *obj)
{
    AirohaGswState *s = AIROHA_GSW(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    int i;

    memory_region_init_io(&s->iomem, obj, &gsw_mmio_ops, s,
                          TYPE_AIROHA_GSW, GSW_MMIO_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);

    for (i = 0; i < AIROHA_GSW_NUM_NIC_PORTS; i++) {
        char name[16];

        snprintf(name, sizeof(name), "port%d", i + 1);
        object_initialize_child(obj, name, &s->ports[i],
                                TYPE_AIROHA_GSW_PORT);
        s->ports[i].gsw = s;
        s->ports[i].port = i + GSW_NIC_FIRST_PORT;
    }
}

static void airoha_gsw_realize(DeviceState *dev, Error **errp)
{
    static const char *const aliases[AIROHA_GSW_NUM_NIC_PORTS] = {
        "lan1", "lan2", "lan3", "lan4",
    };
    AirohaGswState *s = AIROHA_GSW(dev);
    int i;

    for (i = 0; i < AIROHA_GSW_NUM_NIC_PORTS; i++) {
        qemu_configure_nic_device(DEVICE(&s->ports[i]), true, aliases[i]);
        if (!qdev_realize(DEVICE(&s->ports[i]), NULL, errp)) {
            return;
        }
    }

    airoha_gsw_reset_state(s);
}

static void airoha_gsw_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = airoha_gsw_realize;
    device_class_set_legacy_reset(dc, airoha_gsw_reset);
    dc->desc = "Airoha AN7581 integrated Ethernet switch";
}

static const TypeInfo airoha_gsw_types[] = {
    {
        .name           = TYPE_AIROHA_GSW_PORT,
        .parent         = TYPE_DEVICE,
        .instance_size  = sizeof(AirohaGswPortState),
        .class_init     = airoha_gsw_port_class_init,
    },
    {
        .name           = TYPE_AIROHA_GSW,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(AirohaGswState),
        .instance_init  = airoha_gsw_init,
        .class_init     = airoha_gsw_class_init,
    },
};

DEFINE_TYPES(airoha_gsw_types)
