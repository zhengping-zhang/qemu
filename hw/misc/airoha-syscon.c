/*
 * Airoha AN7581 / EN7581 system controller (syscon-like) register block
 *
 * The AN7581 exposes several register files that Linux accesses through
 * syscon/regmap:
 *
 *  - SCU (0x1fb00000): clock gates, reset control and PCIe control bits
 *  - chip SCU (0x1fa20000): clock source/divider registers and pinctrl
 *    mux/pull/drive configuration
 *  - pbus CSR (0x1fbe3400)
 *  - system-controller (0x1fbf0200): GPIO data/direction/IRQ and PWM
 *    registers, used as the pinctrl parent syscon
 *
 * M1 only requires stable register semantics (writes are stored and read
 * back), plus sane clock divider values so Linux's clk-en7523 driver can
 * calculate non-zero rates (notably the 300MHz bus clock used by the
 * watchdog).  More hardware-accurate reset values can be filled in from
 * the TRM later.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/misc/airoha-syscon.h"
#include "hw/core/qdev-properties.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "system/memory.h"
#include "qapi/error.h"

#define AIROHA_SCU_SIZE          0x970
#define AIROHA_CHIP_SCU_SIZE     0x388
#define AIROHA_PBUS_CSR_SIZE     0x100
#define AIROHA_SYSCTRL_SIZE      0xc0

/* SCU default register values observed on AN7581 hardware */
#define SCU_NP_SCU_PCIC             0x88
#define SCU_NP_SCU_SSTR             0x9c

/* chip SCU clock source/divider registers, see drivers/clk/clk-en7523.c */
#define CHIP_SCU_GSW_CLK_DIV_SEL    0x1b4
#define CHIP_SCU_EMI_CLK_DIV_SEL    0x1b8
#define CHIP_SCU_BUS_CLK_DIV_SEL    0x1bc
#define CHIP_SCU_SPI_CLK_DIV_SEL    0x1c4
#define CHIP_SCU_SPI_CLK_FREQ_SEL   0x1c8
#define CHIP_SCU_NPU_CLK_DIV_SEL    0x1fc
#define CHIP_SCU_CRYPTO_CLKSRC2     0x20c

static void airoha_syscon_set32(AirohaSysconState *s, hwaddr offset,
                                uint32_t value)
{
    if (offset + sizeof(uint32_t) <= s->size) {
        stl_le_p(s->regs + offset, value);
    }
}

static void airoha_syscon_reset(DeviceState *dev)
{
    AirohaSysconState *s = AIROHA_SYSCON(dev);

    memset(s->regs, 0, s->size);

    switch (s->variant) {
    case AIROHA_SYSCON_CHIP_SCU: {
        /*
         * Default clock configuration chosen to produce sensible rates:
         *   GSW    = 500MHz
         *   EMI    = 540MHz
         *   BUS    = 600MHz / 2 = 300MHz
         *   SPI    = 400MHz / 8 = 50MHz
         *   SLIC   = 100MHz / 20 = 5MHz
         *   NPU    = 800MHz
         *   crypto = 540MHz, eMMC = 200MHz, switch_mdc = 25MHz
         * These are overwritten by Linux if it programs a divider.
         */
        airoha_syscon_set32(s, CHIP_SCU_GSW_CLK_DIV_SEL, 0x00000100);
        airoha_syscon_set32(s, CHIP_SCU_EMI_CLK_DIV_SEL, 0x00000000);
        airoha_syscon_set32(s, CHIP_SCU_BUS_CLK_DIV_SEL, 0x00000001);
        airoha_syscon_set32(s, CHIP_SCU_SPI_CLK_DIV_SEL, 0x00000400);
        airoha_syscon_set32(s, CHIP_SCU_SPI_CLK_FREQ_SEL, 0x00000000);
        airoha_syscon_set32(s, CHIP_SCU_NPU_CLK_DIV_SEL, 0x00000000);
        airoha_syscon_set32(s, CHIP_SCU_CRYPTO_CLKSRC2, 0x00000000);
        break;
    }
    case AIROHA_SYSCON_SCU:
        /* Values read back from real AN7581 hardware after reset/boot. */
        airoha_syscon_set32(s, SCU_NP_SCU_PCIC, 0x37c18002);
        airoha_syscon_set32(s, SCU_NP_SCU_SSTR, 0x00000301);
        break;
    case AIROHA_SYSCON_PBUS_CSR:
    case AIROHA_SYSCON_SYSCTRL:
    default:
        break;
    }
}

static uint64_t airoha_syscon_read(void *opaque, hwaddr addr, unsigned size)
{
    AirohaSysconState *s = opaque;
    uint64_t value = 0;

    if (addr + size > s->size) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: read out of range offset 0x%" HWADDR_PRIx
                      " size %u\n", DEVICE(s)->canonical_path, addr, size);
        return 0;
    }

    for (unsigned i = 0; i < size; i++) {
        value |= (uint64_t)s->regs[addr + i] << (8 * i);
    }
    return value;
}

static void airoha_syscon_write(void *opaque, hwaddr addr,
                                uint64_t value, unsigned size)
{
    AirohaSysconState *s = opaque;

    if (addr + size > s->size) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: write out of range offset 0x%" HWADDR_PRIx
                      " size %u value 0x%" PRIx64 "\n",
                      DEVICE(s)->canonical_path, addr, size, value);
        return;
    }

    for (unsigned i = 0; i < size; i++) {
        s->regs[addr + i] = value >> (8 * i);
    }
}

static const MemoryRegionOps airoha_syscon_ops = {
    .read = airoha_syscon_read,
    .write = airoha_syscon_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void airoha_syscon_realize(DeviceState *dev, Error **errp)
{
    AirohaSysconState *s = AIROHA_SYSCON(dev);

    if (s->size == 0) {
        error_setg(errp, "airoha-syscon: size property must be non-zero");
        return;
    }

    s->regs = g_malloc0(s->size);
    airoha_syscon_reset(dev);
    memory_region_init_io(&s->iomem, OBJECT(s), &airoha_syscon_ops, s,
                          "airoha-syscon", s->size);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
}

static const Property airoha_syscon_properties[] = {
    DEFINE_PROP_UINT32("variant", AirohaSysconState, variant,
                       AIROHA_SYSCON_SCU),
    DEFINE_PROP_UINT32("size", AirohaSysconState, size, 0x1000),
};

static void airoha_syscon_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = airoha_syscon_realize;
    device_class_set_props(dc, airoha_syscon_properties);
    device_class_set_legacy_reset(dc, airoha_syscon_reset);
    dc->desc = "Airoha AN7581 syscon register block";
}

static const TypeInfo airoha_syscon_info = {
    .name          = TYPE_AIROHA_SYSCON,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AirohaSysconState),
    .class_init    = airoha_syscon_class_init,
};

static void airoha_syscon_register_types(void)
{
    type_register_static(&airoha_syscon_info);
}

type_init(airoha_syscon_register_types)
