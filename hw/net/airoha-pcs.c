/*
 * Airoha AN7581 / EN7581 Ethernet PCS / SerDes register model
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/net/airoha-pcs.h"
#include "hw/net/airoha-eth.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "system/memory.h"

/*
 * Offset of the USXGMII window (0x1fa75900) inside the combined
 * 0x1fa70000..0x1fa7bfff PCS/SerDes block.
 */
#define PCS_USXGMII_BASE          0x5900
#define PCS_PMA_BASE              0xb000

#define PCS_USXGMII_PCS_STUS_1    (PCS_USXGMII_BASE + 0x004)
#define PCS_USXGMII_10G_STUS_1    (PCS_USXGMII_BASE + 0x030)
#define PCS_USXGMII_AN_STATS_0    (PCS_USXGMII_BASE + 0x310)
#define PCS_USXGMII_AN_STATS_2    (PCS_USXGMII_BASE + 0x318)

#define PCS_PMA_DIG_RO_RESERVE_2  (PCS_PMA_BASE + 0x380)
#define PCS_PMA_RX_FREQDET        (PCS_PMA_BASE + 0x530)

#define PCS_RX_LINK_STATUS_UP     BIT(2)
#define PCS_10G_RX_LINK_STATUS    BIT(12)
#define PCS_AN_STATS_2_COMPLETE   BIT(24)
#define PCS_RX_SIGDET             BIT(8)
#define PCS_FBCK_LOCK             BIT(0)

#define PCS_USXGMII_LINK_WORD     (0x8000 | 0x1000 | 0x0600)

static bool airoha_pcs_link_up(AirohaPcsState *s)
{
    return s->eth && airoha_eth_wan_link_up(s->eth);
}

static uint64_t airoha_pcs_mac_read(void *opaque, hwaddr addr, unsigned size)
{
    AirohaPcsState *s = opaque;

    if (size != 4 || (addr & 3) || addr + 4 > AIROHA_PCS_MAC_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-pcs: bad MAC read @0x%" HWADDR_PRIx
                      " size %u\n", addr, size);
        return 0;
    }
    return s->mac_regs[addr / 4];
}

static void airoha_pcs_mac_write(void *opaque, hwaddr addr,
                                 uint64_t value, unsigned size)
{
    AirohaPcsState *s = opaque;

    if (size != 4 || (addr & 3) || addr + 4 > AIROHA_PCS_MAC_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-pcs: bad MAC write @0x%" HWADDR_PRIx
                      " size %u value 0x%" PRIx64 "\n", addr, size, value);
        return;
    }
    s->mac_regs[addr / 4] = value;
}

static uint64_t airoha_pcs_ana_read(void *opaque, hwaddr addr, unsigned size)
{
    AirohaPcsState *s = opaque;
    uint32_t val;
    bool link;

    if (size != 4 || (addr & 3) || addr + 4 > AIROHA_PCS_ANA_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-pcs: bad ANA read @0x%" HWADDR_PRIx
                      " size %u\n", addr, size);
        return 0;
    }

    val = s->ana_regs[addr / 4];
    link = airoha_pcs_link_up(s);

    switch (addr) {
    case PCS_USXGMII_PCS_STUS_1:
        if (link) {
            val |= PCS_RX_LINK_STATUS_UP;
        }
        break;
    case PCS_USXGMII_10G_STUS_1:
        if (link) {
            val |= PCS_10G_RX_LINK_STATUS;
        }
        break;
    case PCS_USXGMII_AN_STATS_0:
        val = (val & 0xffff0000u) |
              (link ? PCS_USXGMII_LINK_WORD : 0);
        break;
    case PCS_USXGMII_AN_STATS_2:
        if (link) {
            val |= PCS_AN_STATS_2_COMPLETE;
        }
        break;
    case PCS_PMA_DIG_RO_RESERVE_2:
        if (link) {
            val |= PCS_RX_SIGDET;
        }
        break;
    case PCS_PMA_RX_FREQDET:
        /* Keep the optional legacy manual-calibration path happy. */
        val |= PCS_FBCK_LOCK;
        break;
    default:
        break;
    }

    return val;
}

static void airoha_pcs_ana_write(void *opaque, hwaddr addr,
                                 uint64_t value, unsigned size)
{
    AirohaPcsState *s = opaque;

    if (size != 4 || (addr & 3) || addr + 4 > AIROHA_PCS_ANA_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-pcs: bad ANA write @0x%" HWADDR_PRIx
                      " size %u value 0x%" PRIx64 "\n", addr, size, value);
        return;
    }
    s->ana_regs[addr / 4] = value;
}

static const MemoryRegionOps airoha_pcs_mac_ops = {
    .read = airoha_pcs_mac_read,
    .write = airoha_pcs_mac_write,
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

static const MemoryRegionOps airoha_pcs_ana_ops = {
    .read = airoha_pcs_ana_read,
    .write = airoha_pcs_ana_write,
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

static void airoha_pcs_reset_state(AirohaPcsState *s)
{
    memset(s->mac_regs, 0, sizeof(s->mac_regs));
    memset(s->ana_regs, 0, sizeof(s->ana_regs));
}

static void airoha_pcs_reset(DeviceState *dev)
{
    airoha_pcs_reset_state(AIROHA_PCS(dev));
}

static void airoha_pcs_init(Object *obj)
{
    AirohaPcsState *s = AIROHA_PCS(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->mac_iomem, obj, &airoha_pcs_mac_ops, s,
                          TYPE_AIROHA_PCS ".mac", AIROHA_PCS_MAC_SIZE);
    memory_region_init_io(&s->ana_iomem, obj, &airoha_pcs_ana_ops, s,
                          TYPE_AIROHA_PCS ".ana", AIROHA_PCS_ANA_SIZE);
    sysbus_init_mmio(sbd, &s->mac_iomem);
    sysbus_init_mmio(sbd, &s->ana_iomem);
}

static void airoha_pcs_realize(DeviceState *dev, Error **errp)
{
    airoha_pcs_reset_state(AIROHA_PCS(dev));
}

static void airoha_pcs_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = airoha_pcs_realize;
    device_class_set_legacy_reset(dc, airoha_pcs_reset);
    dc->desc = "Airoha AN7581 Ethernet PCS/SerDes";
}

static const TypeInfo airoha_pcs_types[] = {
    {
        .name          = TYPE_AIROHA_PCS,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(AirohaPcsState),
        .instance_init = airoha_pcs_init,
        .class_init    = airoha_pcs_class_init,
    },
};

DEFINE_TYPES(airoha_pcs_types)
