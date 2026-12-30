/*
 * Airoha AN7581 / EN7581 PCIe Gen3 host and PCIe PHY models
 *
 * The host model implements enough of the MediaTek/Airoha Gen3 controller
 * (pcie-mediatek-gen3) for the unmodified Linux driver to bring the link up
 * and enumerate the bus: reset/link status, configuration TLPs through
 * CFGNUM + the 0x1000 window, INTx and MSI capture.  A QEMU generic PCIe
 * root port is used as the RC; the slot contains the card named by the
 * "card" property (the AN7581 machine attaches an MT7992 Wi-Fi endpoint on
 * pcie0/pcie1, while a small placeholder device remains the fallback).
 * Address translation tables are not modelled: the DT ranges map PCI
 * addresses 1:1 to CPU addresses.
 *
 * The PHY model maps the six register windows referenced by the EN7581 PCIe
 * PHY driver and stores the analogue/SerDes programming writes.  It exists
 * so the stock phy-airoha-pcie driver (CSR-2L, PMA0/1, Tx-Rx detect time,
 * Rx AEQ) probes and completes its init sequence instead of aborting the
 * PCIe controller probe on an unmapped MMIO access.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/arm/airoha-pcie.h"
#include "hw/core/qdev-properties.h"
#include "hw/pci/msi.h"
#include "hw/pci/pci.h"
#include "hw/pci/pci_bridge.h"
#include "hw/pci/pci_bus.h"
#include "hw/pci/pci_host.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "system/address-spaces.h"
#include "system/memory.h"

#define PCIE_SETTING            0x80
#define PCIE_BASE_CFG           0x14
#define PCIE_CFGNUM             0x140
#define  CFG_BYTE_EN(v)         (((v) >> 16) & 0xf)
#define  CFG_FORCE_BYTE_EN      BIT(20)
#define PCIE_RST_CTRL           0x148
#define PCIE_LTSSM_STATUS       0x150
#define PCIE_LINK_STATUS        0x154
#define  PORT_LINKUP            BIT(8)
#define PCIE_INT_ENABLE         0x180
#define PCIE_INT_STATUS         0x184
#define  INT_MSI_SHIFT          8
#define  INT_INTX_SHIFT         24
#define PCIE_MSI_SET_ENABLE     0x190
#define PCIE_MSI_SET_BASE       0xc00
#define  MSI_SET_STRIDE         0x10
#define  MSI_SET_STATUS         0x04
#define  MSI_SET_ENABLE_OFF     0x08
#define PCIE_CFG_WIN            0x1000

#define LTSSM_L0                0x10
#define LTSSM_DETECT_QUIET      0x00

/* PCIe PHY register offsets used by the Linux driver */
#define PCIE_PMA_RO_RX_FREQDET  0x0530
#define PCIE_RO_FBCK_LOCK       BIT(0)

/* ------------------------------------------------------------------ */
/* Placeholder PCIe endpoint                                           */

static void airoha_pcie_dev_realize(PCIDevice *pci_dev, Error **errp)
{
    pci_set_byte(pci_dev->config + PCI_INTERRUPT_PIN, 0);
}

static void airoha_pcie_dev_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = airoha_pcie_dev_realize;
    k->vendor_id = 0x1b36;
    k->device_id = 0x7581;
    k->revision = 0x01;
    k->class_id = 0x0680; /* bridge device */
    dc->desc = "Airoha AN7581 PCIe placeholder endpoint";
    set_bit(DEVICE_CATEGORY_BRIDGE, dc->categories);
}

/* ------------------------------------------------------------------ */
/* PCIe host controller                                                */

static bool airoha_pcie_card_present(AirohaPcieState *s)
{
    PCIBus *sec;

    if (!s->root) {
        return false;
    }
    sec = pci_bridge_get_sec_bus(PCI_BRIDGE(s->root));
    return pci_find_device(sec, pci_bus_num(sec), 0) != NULL;
}

static bool airoha_pcie_link_up(AirohaPcieState *s)
{
    /*
     * EN7581 uses SKIP_PCIE_RSTB: PE_RSTB is driven by the dedicated
     * PERSTOUT reset line rather than PCIE_RST_CTRL.  The link can only
     * come up after the PCIe PHY/SerDes has been programmed by the PHY
     * driver and a device is present in the root port slot.
     */
    if (s->phy && !s->phy->initialized) {
        return false;
    }
    return airoha_pcie_card_present(s);
}

static uint32_t airoha_pcie_int_status(AirohaPcieState *s)
{
    uint32_t st = s->intx << INT_INTX_SHIFT;
    int i;

    for (i = 0; i < AIROHA_PCIE_MSI_SETS; i++) {
        uint32_t base = (PCIE_MSI_SET_BASE + i * MSI_SET_STRIDE) / 4;
        uint32_t en = s->r[base + MSI_SET_ENABLE_OFF / 4];
        if (s->msi_status[i] & en) {
            st |= BIT(INT_MSI_SHIFT + i);
        }
    }
    return st;
}

static void airoha_pcie_update_irq(AirohaPcieState *s)
{
    if (s->irq) {
        qemu_set_irq(s->irq,
                     !!(airoha_pcie_int_status(s) &
                        s->r[PCIE_INT_ENABLE / 4]));
    }
}

static void airoha_pcie_set_irq(void *opaque, int pin, int level)
{
    AirohaPcieState *s = opaque;

    if (level) {
        s->intx |= BIT(pin);
    } else {
        s->intx &= ~BIT(pin);
    }
    airoha_pcie_update_irq(s);
}

static PCIDevice *airoha_pcie_cfg_target(AirohaPcieState *s)
{
    uint32_t cfg = s->r[PCIE_CFGNUM / 4];
    PCIHostState *h = PCI_HOST_BRIDGE(s);

    if (!airoha_pcie_link_up(s) && ((cfg >> 8) & 0xff) != 0) {
        return NULL;
    }
    return pci_find_device(h->bus, (cfg >> 8) & 0xff, cfg & 0xff);
}

static uint64_t airoha_pcie_read(void *opaque, hwaddr off, unsigned size)
{
    AirohaPcieState *s = opaque;

    if (off + size > AIROHA_PCIE_REG_SIZE) {
        return ~0u;
    }
    if (off >= PCIE_CFG_WIN) {
        PCIDevice *d = airoha_pcie_cfg_target(s);
        hwaddr where = off - PCIE_CFG_WIN;

        if (!d) {
            return ~0u;
        }
        return pci_host_config_read_common(d, where, pci_config_size(d), size);
    }

    switch (off) {
    case PCIE_BASE_CFG:
        /* Report Gen3 (0x7 -> fls() == 3) as supported speed mask. */
        return 0x700;
    case PCIE_LTSSM_STATUS:
        return (airoha_pcie_link_up(s) ? LTSSM_L0 : LTSSM_DETECT_QUIET)
               << 24;
    case PCIE_LINK_STATUS:
        return airoha_pcie_link_up(s) ? PORT_LINKUP : 0;
    case PCIE_INT_STATUS:
        return airoha_pcie_int_status(s);
    default:
        break;
    }
    if (off >= PCIE_MSI_SET_BASE &&
        off < PCIE_MSI_SET_BASE + AIROHA_PCIE_MSI_SETS * MSI_SET_STRIDE &&
        (off & (MSI_SET_STRIDE - 1)) == MSI_SET_STATUS) {
        int set = (off - PCIE_MSI_SET_BASE) / MSI_SET_STRIDE;
        return s->msi_status[set];
    }
    return s->r[off / 4];
}

static void airoha_pcie_write(void *opaque, hwaddr off,
                              uint64_t val, unsigned size)
{
    AirohaPcieState *s = opaque;

    if (off + size > AIROHA_PCIE_REG_SIZE) {
        return;
    }
    if (off >= PCIE_CFG_WIN) {
        PCIDevice *d = airoha_pcie_cfg_target(s);
        hwaddr where = off - PCIE_CFG_WIN;
        uint32_t cfg = s->r[PCIE_CFGNUM / 4];

        if (!d) {
            return;
        }
        if (size == 4 && (cfg & CFG_FORCE_BYTE_EN)) {
            uint32_t be = CFG_BYTE_EN(cfg);
            int i;

            for (i = 0; i < 4; i++) {
                if (be & BIT(i)) {
                    pci_host_config_write_common(d, (where & ~3) + i,
                                                 pci_config_size(d),
                                                 (val >> (8 * i)) & 0xff, 1);
                }
            }
        } else {
            pci_host_config_write_common(d, where, pci_config_size(d),
                                         val, size);
        }
        return;
    }

    if (off >= PCIE_MSI_SET_BASE &&
        off < PCIE_MSI_SET_BASE + AIROHA_PCIE_MSI_SETS * MSI_SET_STRIDE) {
        int set = (off - PCIE_MSI_SET_BASE) / MSI_SET_STRIDE;

        switch (off & (MSI_SET_STRIDE - 1)) {
        case 0:
            /*
             * MSI capture address: a device MSI write carries the vector
             * number (< 32) in the low byte.
             */
            if (val < 32) {
                s->msi_status[set] |= BIT(val);
                airoha_pcie_update_irq(s);
                return;
            }
            break;
        case MSI_SET_STATUS:
            s->msi_status[set] &= ~(uint32_t)val;
            airoha_pcie_update_irq(s);
            return;
        case MSI_SET_ENABLE_OFF:
            s->r[off / 4] = val;
            airoha_pcie_update_irq(s);
            return;
        default:
            break;
        }
    }

    switch (off) {
    case PCIE_RST_CTRL:
        /* ResetBRG is a command and clears when the reset has completed. */
        /* Internal registers and live endpoint interrupt levels survive it. */
        s->r[off / 4] = val & ~BIT(2);
        return;
    case PCIE_INT_STATUS:
        /* INTx follows the input level; MSI status is in the MSI sets. */
        return;
    case PCIE_INT_ENABLE:
        s->r[off / 4] = val;
        airoha_pcie_update_irq(s);
        return;
    default:
        break;
    }
    s->r[off / 4] = val;
}

static const MemoryRegionOps airoha_pcie_ops = {
    .read = airoha_pcie_read,
    .write = airoha_pcie_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static void airoha_pcie_reset_state(AirohaPcieState *s)
{
    memset(s->r, 0, sizeof(s->r));
    s->r[PCIE_RST_CTRL / 4] = 0x8708;
    memset(s->msi_status, 0, sizeof(s->msi_status));
    s->intx = 0;
    airoha_pcie_update_irq(s);
}

static void airoha_pcie_reset(DeviceState *dev)
{
    airoha_pcie_reset_state(AIROHA_PCIE(dev));
}

static const char *airoha_pcie_root_bus_path(PCIHostState *h,
                                             PCIBus *rootbus)
{
    AirohaPcieState *s = AIROHA_PCIE(h);

    return s->bus_path ?: "0000:00";
}

static void airoha_pcie_init(Object *obj)
{
    AirohaPcieState *s = AIROHA_PCIE(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->regs, obj, &airoha_pcie_ops, s,
                          TYPE_AIROHA_PCIE, AIROHA_PCIE_REG_SIZE);
    sysbus_init_mmio(sbd, &s->regs);
    sysbus_init_irq(sbd, &s->irq);
}

static void airoha_pcie_realize(DeviceState *dev, Error **errp)
{
    AirohaPcieState *s = AIROHA_PCIE(dev);
    PCIHostState *h = PCI_HOST_BRIDGE(dev);
    MemoryRegion *sysmem = get_system_memory();
    const char *card;

    if (!s->mem_base || !s->mem_size) {
        error_setg(errp, "%s: mem-base/mem-size must be set",
                   TYPE_AIROHA_PCIE);
        return;
    }

    memory_region_init(&s->mem, OBJECT(s), "airoha-pcie-mem", UINT64_MAX);
    memory_region_init(&s->io, OBJECT(s), "airoha-pcie-io", 0x10000);
    memory_region_init_alias(&s->mem_win, OBJECT(s), "airoha-pcie-mem-win",
                             &s->mem, s->mem_base, s->mem_size);
    memory_region_add_subregion(sysmem, s->mem_base, &s->mem_win);

    msi_nonbroken = true;

    h->bus = pci_register_root_bus(dev, NULL, airoha_pcie_set_irq,
                                   pci_swizzle_map_irq_fn, s,
                                   &s->mem, &s->io, 0, 4, TYPE_PCIE_BUS);

    /* The RC: bus 0, device 0, with the slot on its secondary bus. */
    s->root = pci_new(PCI_DEVFN(0, 0), "pcie-root-port");
    qdev_prop_set_uint8(DEVICE(s->root), "chassis", s->chassis ?: 1);
    qdev_prop_set_uint16(DEVICE(s->root), "slot", s->slot);
    if (!pci_realize_and_unref(s->root, h->bus, errp)) {
        return;
    }

    card = s->card ?: TYPE_AIROHA_PCIE_DEV;
    if (*card) {
        PCIBus *sec = pci_bridge_get_sec_bus(PCI_BRIDGE(s->root));
        PCIDevice *carddev = pci_new(PCI_DEVFN(0, 0), card);

        if (!pci_realize_and_unref(carddev, sec, errp)) {
            return;
        }
    }

    airoha_pcie_reset_state(s);
}

static const Property airoha_pcie_properties[] = {
    DEFINE_PROP_STRING("card", AirohaPcieState, card),
    DEFINE_PROP_STRING("bus-path", AirohaPcieState, bus_path),
    DEFINE_PROP_UINT64("mem-base", AirohaPcieState, mem_base, 0),
    DEFINE_PROP_UINT64("mem-size", AirohaPcieState, mem_size, 0),
    DEFINE_PROP_UINT8("chassis", AirohaPcieState, chassis, 0),
    DEFINE_PROP_UINT16("slot", AirohaPcieState, slot, 0),
};

static void airoha_pcie_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIHostBridgeClass *hc = PCI_HOST_BRIDGE_CLASS(klass);

    hc->root_bus_path = airoha_pcie_root_bus_path;
    dc->realize = airoha_pcie_realize;
    device_class_set_legacy_reset(dc, airoha_pcie_reset);
    device_class_set_props(dc, airoha_pcie_properties);
    dc->user_creatable = false;
    set_bit(DEVICE_CATEGORY_BRIDGE, dc->categories);
}

/* ------------------------------------------------------------------ */
/* PCIe PHY register model                                             */

static uint64_t airoha_pcie_phy_read(void *opaque, hwaddr off, unsigned size)
{
    AirohaPciePhyBlock *b = opaque;

    if (size != 4 || (off & 3) || off + 4 > AIROHA_PCIE_PHY_BLOCK_SIZE) {
        return 0;
    }
    if ((b->id == AIROHA_PCIE_PHY_PMA0 || b->id == AIROHA_PCIE_PHY_PMA1) &&
        off == PCIE_PMA_RO_RX_FREQDET) {
        /*
         * Report the frequency lock bit immediately so the driver's
         * calibration loop doesn't spin through all retries.
         */
        return PCIE_RO_FBCK_LOCK;
    }
    return b->regs[off / 4];
}

static void airoha_pcie_phy_write(void *opaque, hwaddr off,
                                  uint64_t val, unsigned size)
{
    AirohaPciePhyBlock *b = opaque;

    if (size != 4 || (off & 3) || off + 4 > AIROHA_PCIE_PHY_BLOCK_SIZE) {
        return;
    }
    b->regs[off / 4] = val;
    if (b->id == AIROHA_PCIE_PHY_PMA0 || b->id == AIROHA_PCIE_PHY_PMA1) {
        b->phy->initialized = true;
    }
}

static const MemoryRegionOps airoha_pcie_phy_ops = {
    .read = airoha_pcie_phy_read,
    .write = airoha_pcie_phy_write,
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

static void airoha_pcie_phy_reset(DeviceState *dev)
{
    AirohaPciePhyState *s = AIROHA_PCIE_PHY(dev);
    int i;

    for (i = 0; i < AIROHA_PCIE_PHY_NUM_BLOCKS; i++) {
        memset(s->blocks[i].regs, 0, sizeof(s->blocks[i].regs));
    }
    s->initialized = false;
}

static void airoha_pcie_phy_init(Object *obj)
{
    static const char *const names[AIROHA_PCIE_PHY_NUM_BLOCKS] = {
        "pcie-phy-csr-2l",
        "pcie-phy-pma0",
        "pcie-phy-pma1",
        "pcie-phy-p0-dtime",
        "pcie-phy-p1-dtime",
        "pcie-phy-rx-aeq",
    };
    AirohaPciePhyState *s = AIROHA_PCIE_PHY(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    int i;

    for (i = 0; i < AIROHA_PCIE_PHY_NUM_BLOCKS; i++) {
        s->blocks[i].phy = s;
        s->blocks[i].id = i;
        memory_region_init_io(&s->iomem[i], obj, &airoha_pcie_phy_ops,
                              &s->blocks[i], names[i],
                              AIROHA_PCIE_PHY_BLOCK_SIZE);
        sysbus_init_mmio(sbd, &s->iomem[i]);
    }
}

static void airoha_pcie_phy_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, airoha_pcie_phy_reset);
    dc->desc = "Airoha AN7581 PCIe PHY register block";
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

/* ------------------------------------------------------------------ */

static const TypeInfo airoha_pcie_types[] = {
    {
        .name           = TYPE_AIROHA_PCIE_DEV,
        .parent         = TYPE_PCI_DEVICE,
        .instance_size  = sizeof(AirohaPcieDevState),
        .class_init     = airoha_pcie_dev_class_init,
        .interfaces     = (const InterfaceInfo[]) {
            { INTERFACE_PCIE_DEVICE },
            { },
        },
    },
    {
        .name           = TYPE_AIROHA_PCIE,
        .parent         = TYPE_PCI_HOST_BRIDGE,
        .instance_size  = sizeof(AirohaPcieState),
        .instance_init  = airoha_pcie_init,
        .class_init     = airoha_pcie_class_init,
    },
    {
        .name           = TYPE_AIROHA_PCIE_PHY,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(AirohaPciePhyState),
        .instance_init  = airoha_pcie_phy_init,
        .class_init     = airoha_pcie_phy_class_init,
    },
};

DEFINE_TYPES(airoha_pcie_types)
