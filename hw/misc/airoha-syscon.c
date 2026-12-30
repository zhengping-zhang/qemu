/*
 * Airoha AN7581 / EN7581 system controller (syscon-like) register block
 *
 * The AN7581 exposes several register files that Linux accesses through
 * syscon/regmap:
 *
 *  - SCU (0x1fb00000): clock gates, reset control, PCIe control bits,
 *    PMC reset-cause status
 *  - chip SCU (0x1fa20000): clock source/divider registers, clock gating,
 *    and pinctrl mux/pull/drive configuration
 *  - pbus CSR (0x1fbe3400)
 *  - system-controller (0x1fbf0200): GPIO data/direction/IRQ and PWM
 *    registers, used as the pinctrl parent syscon
 *
 * Register reset values follow the AN7581 Internal Programming Guide
 * (v0.2) unless noted otherwise.  A few reset-cause/RO semantics are
 * modelled explicitly, and asserting RSTCTRL1 bits resets the
 * corresponding modelled device.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/misc/airoha-syscon.h"
#include "hw/i2c/airoha-i2c.h"
#include "hw/net/airoha-eth.h"
#include "hw/net/airoha-gsw.h"
#include "hw/sd/airoha-msdc.h"
#include "hw/ssi/airoha-snfi.h"
#include "hw/watchdog/airoha-wdt.h"
#include "hw/char/serial-mm.h"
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

/* SCU registers */
#define SCU_PDIDR                0x5c
#define SCU_PMC                  0x80
#define SCU_NP_SCU_PCIC          0x88
#define SCU_NP_SCU_SSTR          0x9c
#define SCU_RST_CTRL2            0x830
#define SCU_RST_CTRL1            0x834

#define SCU_PMC_WDOG_RST         BIT(31)
#define SCU_PMC_SYS_SW_RST       BIT(30)
#define SCU_PMC_W1C_BITS         (SCU_PMC_WDOG_RST | SCU_PMC_SYS_SW_RST)

/* RSTCTRL1 bits for modelled devices */
#define SCU_RST1_TIMER           BIT(8)
#define SCU_RST1_UART            BIT(12)
#define SCU_RST1_GPIO            BIT(13)
#define SCU_RST1_FE_PDMA         BIT(1)
#define SCU_RST1_FE_QDMA         BIT(2)
#define SCU_RST1_I2C_MASTER      BIT(16)
#define SCU_RST1_SFC             BIT(18)
#define SCU_RST1_FE              BIT(21)
#define SCU_RST1_GSW             BIT(23)

/* RSTCTRL2 bits for modelled devices */
#define SCU_RST2_EMMC            BIT(25)
#define SCU_RST2_I2C2            BIT(6)

/* chip SCU clock source/divider and gating registers */
#define CHIP_SCU_GSW_CLK_DIV_SEL     0x1b4
#define CHIP_SCU_EMI_CLK_DIV_SEL     0x1b8
#define CHIP_SCU_BUS_CLK_DIV_SEL     0x1bc
#define CHIP_SCU_SPI_CLK_DIV_SEL     0x1c4
#define CHIP_SCU_SPI_CLK_FREQ_SEL    0x1c8
#define CHIP_SCU_NPU_CLK_DIV_SEL     0x1fc
#define CHIP_SCU_CRYPTO_CLKSRC2      0x20c

#define CHIP_SCU_CLK_GATE_CPU        0x1e0
#define CHIP_SCU_CLK_GATE_BUS        0x1e4
#define CHIP_SCU_CLK_GATE_BUS1       0x1e8
#define CHIP_SCU_CLK_GATE_PERIPH     0x1ec
#define CHIP_SCU_CLK_GATE_PERIPH1    0x200
#define CHIP_SCU_CLK_GATE_PERIPH2    0x204

/* chip SCU pinctrl configuration registers */
#define CHIP_SCU_I2C_SDA_E2          0x1c
#define CHIP_SCU_I2C_SDA_E4          0x20
#define CHIP_SCU_GPIO_L_E2           0x24
#define CHIP_SCU_GPIO_L_E4           0x28
#define CHIP_SCU_GPIO_H_E2           0x2c
#define CHIP_SCU_GPIO_H_E4           0x30
#define CHIP_SCU_RGMII0_TXCTL_E2     0x34
#define CHIP_SCU_I2C_SDA_PU          0x44
#define CHIP_SCU_LAN_LED0_MAPPING    0x27c
#define CHIP_SCU_LAN_LED1_MAPPING    0x280

/* system-controller / GPIO registers */
#define SYSCTRL_GPIO_CTRL0           0x00
#define SYSCTRL_GPIO_CTRL1           0x20
#define SYSCTRL_GPIO_CTRL2           0x60
#define SYSCTRL_GPIO_CTRL3           0x64
#define SYSCTRL_GPIO_DATA0           0x04
#define SYSCTRL_GPIO_DATA1           0x70
#define SYSCTRL_GPIO_INT0            0x08
#define SYSCTRL_GPIO_INT1            0x7c

static void airoha_syscon_set32(AirohaSysconState *s, hwaddr offset,
                                uint32_t value)
{
    if (offset + sizeof(uint32_t) <= s->size) {
        stl_le_p(s->regs + offset, value);
    }
}

void airoha_syscon_update_bits(AirohaSysconState *s, hwaddr offset,
                               uint32_t mask, uint32_t value)
{
    uint32_t old;

    if (offset + sizeof(uint32_t) > s->size) {
        return;
    }
    old = ldl_le_p(s->regs + offset);
    stl_le_p(s->regs + offset, (old & ~mask) | (value & mask));
}

static void airoha_syscon_apply_reset1(AirohaSysconState *s,
                                      uint32_t old, uint32_t val);
static void airoha_syscon_apply_reset2(AirohaSysconState *s,
                                      uint32_t old, uint32_t val);

static void airoha_syscon_reset(DeviceState *dev)
{
    AirohaSysconState *s = AIROHA_SYSCON(dev);
    bool wdog_reset = false;

    /*
     * PMC bit31 records the previous watchdog reset and is W1C, so keep it
     * across a system reset like the hardware reset-cause latch does.
     */
    if (s->variant == AIROHA_SYSCON_SCU && s->regs &&
        SCU_PMC + sizeof(uint32_t) <= s->size) {
        wdog_reset = ldl_le_p(s->regs + SCU_PMC) & SCU_PMC_WDOG_RST;
    }

    if (s->variant == AIROHA_SYSCON_SCU && s->regs &&
        s->size >= SCU_RST_CTRL1 + 4) {
        airoha_syscon_apply_reset1(s, ldl_le_p(s->regs + SCU_RST_CTRL1), 0);
        airoha_syscon_apply_reset2(s, ldl_le_p(s->regs + SCU_RST_CTRL2), 0);
    }

    memset(s->regs, 0, s->size);

    switch (s->variant) {
    case AIROHA_SYSCON_CHIP_SCU:
        /*
         * Programming Guide v0.2 reset values:
         *   GSW    = 400MHz
         *   EMI    = 540MHz
         *   BUS    = 600MHz / 2 = 300MHz
         *   SPI    = 400MHz / 40 = 10MHz
         *   SLIC   = 100MHz / 20 = 5MHz
         *   NPU    = 800MHz
         *   crypto = 540MHz, eMMC = 200MHz, switch_mdc = 25MHz
         */
        airoha_syscon_set32(s, CHIP_SCU_BUS_CLK_DIV_SEL, 0x00000001);

        airoha_syscon_set32(s, CHIP_SCU_CLK_GATE_CPU, 0x0000000f);
        airoha_syscon_set32(s, CHIP_SCU_CLK_GATE_BUS, 0xffffffff);
        airoha_syscon_set32(s, CHIP_SCU_CLK_GATE_BUS1, 0xffffffff);
        airoha_syscon_set32(s, CHIP_SCU_CLK_GATE_PERIPH, 0xffffffff);
        airoha_syscon_set32(s, CHIP_SCU_CLK_GATE_PERIPH1, 0xffffffff);
        airoha_syscon_set32(s, CHIP_SCU_CLK_GATE_PERIPH2, 0xffffffff);

        airoha_syscon_set32(s, CHIP_SCU_I2C_SDA_E2, 0x00007fff);
        airoha_syscon_set32(s, CHIP_SCU_I2C_SDA_E4, 0x00007fff);
        airoha_syscon_set32(s, CHIP_SCU_GPIO_L_E2, 0xffffffff);
        airoha_syscon_set32(s, CHIP_SCU_GPIO_L_E4, 0xffffffff);
        airoha_syscon_set32(s, CHIP_SCU_GPIO_H_E2, 0xffffffff);
        airoha_syscon_set32(s, CHIP_SCU_GPIO_H_E4, 0xffffffff);
        airoha_syscon_set32(s, CHIP_SCU_RGMII0_TXCTL_E2, 0x00001fff);
        airoha_syscon_set32(s, CHIP_SCU_I2C_SDA_PU, 0x000008fb);
        airoha_syscon_set32(s, CHIP_SCU_LAN_LED0_MAPPING, 0x00043210);
        airoha_syscon_set32(s, CHIP_SCU_LAN_LED1_MAPPING, 0x00043210);
        break;
    case AIROHA_SYSCON_SCU:
        /*
         * Report the E2 silicon product ID.  The airoha PCS driver uses
         * PDIDR.PRODUCT_ID < 2 to select the legacy manual RX calibration
         * path, which requires a locked FBCK signal from the analog PLL.
         */
        airoha_syscon_set32(s, SCU_PDIDR, 0x00000002);
        airoha_syscon_set32(s, SCU_PMC,
                            0x00010000 |
                            (wdog_reset ? SCU_PMC_WDOG_RST : 0));
        airoha_syscon_set32(s, SCU_NP_SCU_PCIC, 0x13c08000);
        airoha_syscon_set32(s, SCU_NP_SCU_SSTR, 0x00000009);
        break;
    case AIROHA_SYSCON_SYSCTRL:
        /* GPIO8's 2-bit field resets to the documented (reserved) mode 3. */
        airoha_syscon_set32(s, SYSCTRL_GPIO_CTRL0, 0x00030000);
        break;
    case AIROHA_SYSCON_PBUS_CSR:
    default:
        break;
    }
}

static uint32_t airoha_syscon_gpio_ctrl(AirohaSysconState *s, int pin)
{
    static const hwaddr ctrl_offsets[4] = {
        SYSCTRL_GPIO_CTRL0, SYSCTRL_GPIO_CTRL1,
        SYSCTRL_GPIO_CTRL2, SYSCTRL_GPIO_CTRL3,
    };
    uint32_t ctrl = ldl_le_p(s->regs + ctrl_offsets[pin / 16]);

    return (ctrl >> (2 * (pin % 16))) & 0x3;
}

static uint32_t airoha_syscon_gpio_data_read(AirohaSysconState *s, bool bank1)
{
    hwaddr latch_off = bank1 ? SYSCTRL_GPIO_DATA1 : SYSCTRL_GPIO_DATA0;
    uint32_t latch = ldl_le_p(s->regs + latch_off);
    uint32_t data = 0;
    int base = bank1 ? 32 : 0;

    /*
     * Output mode (CTRL field == 1) reads back the output latch; input or
     * alternate mode reads the pad input level (no external drive modelled,
     * so that level is 0).
     */
    for (int i = 0; i < 32; i++) {
        int pin = base + i;

        if (airoha_syscon_gpio_ctrl(s, pin) == 1 && (latch & BIT(i))) {
            data |= BIT(i);
        }
    }
    return data;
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

    if (s->variant == AIROHA_SYSCON_SYSCTRL && size == 4 &&
        (addr == SYSCTRL_GPIO_DATA0 || addr == SYSCTRL_GPIO_DATA1)) {
        return airoha_syscon_gpio_data_read(s,
                                            addr == SYSCTRL_GPIO_DATA1);
    }

    for (unsigned i = 0; i < size; i++) {
        value |= (uint64_t)s->regs[addr + i] << (8 * i);
    }
    return value;
}

static void airoha_syscon_reset_line(DeviceState *dev, bool old, bool val)
{
    if (!dev || old == val) {
        return;
    }
    if (val) {
        resettable_assert_reset(OBJECT(dev), RESET_TYPE_COLD);
    } else {
        resettable_release_reset(OBJECT(dev), RESET_TYPE_COLD);
    }
}

static void airoha_syscon_apply_reset1(AirohaSysconState *s,
                                       uint32_t old, uint32_t val)
{
    /* Reset bits are hold-in-reset: 1 asserts, 0 deasserts. */
    uint32_t fe_mask = SCU_RST1_FE | SCU_RST1_FE_PDMA | SCU_RST1_FE_QDMA;

    airoha_syscon_reset_line(DEVICE(s->watchdog), old & SCU_RST1_TIMER,
                            val & SCU_RST1_TIMER);
    airoha_syscon_reset_line(DEVICE(s->uart), old & SCU_RST1_UART,
                            val & SCU_RST1_UART);
    airoha_syscon_reset_line(DEVICE(s->sysctrl), old & SCU_RST1_GPIO,
                            val & SCU_RST1_GPIO);
    airoha_syscon_reset_line(DEVICE(s->eth), old & fe_mask, val & fe_mask);
    airoha_syscon_reset_line(DEVICE(s->gsw), old & SCU_RST1_GSW,
                            val & SCU_RST1_GSW);
    airoha_syscon_reset_line(DEVICE(s->i2c[0]), old & SCU_RST1_I2C_MASTER,
                            val & SCU_RST1_I2C_MASTER);
    airoha_syscon_reset_line(DEVICE(s->snfi), old & SCU_RST1_SFC,
                            val & SCU_RST1_SFC);
}

static void airoha_syscon_apply_reset2(AirohaSysconState *s,
                                       uint32_t old, uint32_t val)
{
    airoha_syscon_reset_line(DEVICE(s->msdc), old & SCU_RST2_EMMC,
                            val & SCU_RST2_EMMC);
    airoha_syscon_reset_line(DEVICE(s->i2c[1]), old & SCU_RST2_I2C2,
                            val & SCU_RST2_I2C2);
}

static void airoha_syscon_write(void *opaque, hwaddr addr,
                                uint64_t value, unsigned size)
{
    AirohaSysconState *s = opaque;

    if (device_is_in_reset(DEVICE(s))) {
        return;
    }

    if (addr + size > s->size) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: write out of range offset 0x%" HWADDR_PRIx
                      " size %u value 0x%" PRIx64 "\n",
                      DEVICE(s)->canonical_path, addr, size, value);
        return;
    }

    if (size < 4) {
        hwaddr base = addr & ~3;
        unsigned shift = (addr & 3) * 8;
        uint32_t mask = ((1ULL << (size * 8)) - 1) << shift;
        uint32_t old = ldl_le_p(s->regs + base);

        if (s->variant == AIROHA_SYSCON_SCU && base == SCU_PMC) {
            old &= ~SCU_PMC_W1C_BITS;
        }
        if (s->variant == AIROHA_SYSCON_SYSCTRL &&
            (base == SYSCTRL_GPIO_INT0 || base == SYSCTRL_GPIO_INT1)) {
            old = 0;
        }
        airoha_syscon_write(s, base,
                            (old & ~mask) | ((value << shift) & mask), 4);
        return;
    }

    if (size == 4 && (addr & 3) == 0) {
        uint32_t w = (uint32_t)value;
        uint32_t old;

        if (s->variant == AIROHA_SYSCON_SCU) {
            switch (addr) {
            case SCU_PMC:
                /* Reset cause bits are W1C. */
                old = ldl_le_p(s->regs + addr);
                w = (w & ~SCU_PMC_W1C_BITS) |
                    (old & SCU_PMC_W1C_BITS & ~w);
                stl_le_p(s->regs + addr, w);
                return;
            case SCU_NP_SCU_PCIC:
                /* bit21 pcie_phy_p0_mode_sel is RO. */
                old = ldl_le_p(s->regs + addr);
                w = (w & ~BIT(21)) | (old & BIT(21));
                stl_le_p(s->regs + addr, w);
                return;
            case SCU_NP_SCU_SSTR:
                /* bit8 dying_gasp_sts and bit0 asic_fpga_mode are RO. */
                old = ldl_le_p(s->regs + addr);
                w = (w & ~(BIT(8) | BIT(0))) |
                    (old & (BIT(8) | BIT(0)));
                stl_le_p(s->regs + addr, w);
                return;
            case SCU_RST_CTRL2:
                old = ldl_le_p(s->regs + addr);
                stl_le_p(s->regs + addr, w);
                airoha_syscon_apply_reset2(s, old, w);
                return;
            case SCU_RST_CTRL1:
                old = ldl_le_p(s->regs + addr);
                stl_le_p(s->regs + addr, w);
                airoha_syscon_apply_reset1(s, old, w);
                return;
            default:
                break;
            }
        }

        if (s->variant == AIROHA_SYSCON_SYSCTRL) {
            if (addr == SYSCTRL_GPIO_INT0 || addr == SYSCTRL_GPIO_INT1) {
                /* GPIOINT/GPIOINT1 are W1C status registers. */
                old = ldl_le_p(s->regs + addr);
                stl_le_p(s->regs + addr, old & ~w);
                return;
            }
        }
    }

    for (unsigned i = 0; i < size; i++) {
        s->regs[addr + i] = value >> (8 * i);
    }
    if (s->variant == AIROHA_SYSCON_CHIP_SCU && s->watchdog &&
        addr < CHIP_SCU_BUS_CLK_DIV_SEL + 4 &&
        addr + size > CHIP_SCU_BUS_CLK_DIV_SEL) {
        airoha_wdt_clock_changed(s->watchdog);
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
