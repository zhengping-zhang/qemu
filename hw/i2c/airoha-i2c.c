/*
 * Airoha AN7581 / EN7581 I2C master controller
 *
 * Linux drives this block with drivers/i2c/busses/i2c-mt7621.c using the
 * "airoha,an7581-i2c" compatible.  The IP is the MediaTek MT7621 I2C
 * controller derivative (20 MHz input clock, 100 kHz default bus clock,
 * no SCL stretch on AN7581, SM0 register layout).  Airoha's reset map puts
 * the master reset in SCU RST_CTRL1 bit 16 (EN7581_I2C_MASTER_RST), which
 * is asserted/deasserted by the reset controller; the Linux driver only
 * has a reset line when the DTS describes one.
 *
 * The model executes each SM0CTL1.TRI command synchronously and maps the
 * SM0D0/SM0D1 data page register protocol onto a standard QEMU I2CBus.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/i2c/airoha-i2c.h"

#define REG_SM0CFG2     0x28
#define REG_SM0CTL0     0x40
#define REG_SM0CTL1     0x44
#define REG_SM0D0       0x50
#define REG_SM0D1       0x54
#define REG_PINTEN      0x5c
#define REG_PINTST      0x60
#define REG_PINTCL      0x64
#define REG_SM0CTL2     0x68

#define SM0CTL0_SCL_STATE       BIT(3)
#define SM0CTL0_SDA_STATE       BIT(2)
#define SM0CTL0_EN              BIT(1)
#define SM0CTL0_SCL_STRETCH     BIT(0)
#define SM0CTL0_RO             (BIT(15) | BIT(4) | BIT(3) | BIT(2))
#define SM0CTL0_RW             (BIT(31) | (0xfff << 16) | (3 << 12) | 3)

#define SM0CTL1_TRI             BIT(0)
#define SM0CTL1_MODE_MASK       (0x7 << 4)
#define SM0CTL1_MODE_SHIFT      4
#define SM0CTL1_PGLEN_MASK      (0x7 << 8)
#define SM0CTL1_PGLEN_SHIFT     8
#define SM0CTL1_ACK_MASK        (0xffu << 16)
#define SM0CTL1_ACK_SHIFT       16

#define SM0CTL1_MODE_START      1
#define SM0CTL1_MODE_WRITE      2
#define SM0CTL1_MODE_STOP       3
#define SM0CTL1_MODE_READ_LAST  4
#define SM0CTL1_MODE_READ       5

static uint32_t i2c_reg_read32(AirohaI2cState *s, hwaddr off)
{
    return ldl_le_p(s->regs + off);
}

static void i2c_reg_write32(AirohaI2cState *s, hwaddr off, uint32_t value)
{
    stl_le_p(s->regs + off, value);
}

static void i2c_exec_command(AirohaI2cState *s, uint32_t val)
{
    uint32_t mode = (val >> SM0CTL1_MODE_SHIFT) & 0x7;
    uint32_t page_len = ((val >> SM0CTL1_PGLEN_SHIFT) & 0x7) + 1;
    uint32_t ack = 0;
    uint32_t out;

    if (!(i2c_reg_read32(s, REG_SM0CTL0) & SM0CTL0_EN)) {
        i2c_reg_write32(s, REG_SM0CTL1, val &
                        ~(SM0CTL1_TRI | SM0CTL1_ACK_MASK));
        return;
    }

    switch (mode) {
    case SM0CTL1_MODE_START:
        s->need_addr = true;
        break;

    case SM0CTL1_MODE_WRITE:
        if (s->need_addr) {
            uint8_t addr8 = i2c_reg_read32(s, REG_SM0D0) & 0xff;
            int ret;

            if (page_len != 1) {
                /* 10-bit addressing is not supported by the QEMU I2C API. */
                s->need_addr = false;
                s->transfer_active = false;
                break;
            }
            ret = i2c_start_transfer(s->bus, addr8 >> 1, addr8 & 1);
            s->need_addr = false;
            if (ret == 0) {
                s->transfer_active = true;
                s->read_dir = addr8 & 1;
                ack = 1;
            } else {
                s->transfer_active = false;
                s->read_dir = false;
            }
        } else {
            uint32_t d0 = i2c_reg_read32(s, REG_SM0D0);
            uint32_t d1 = i2c_reg_read32(s, REG_SM0D1);

            for (uint32_t i = 0; i < page_len; i++) {
                uint8_t byte;

                if (i < 4) {
                    byte = (d0 >> (8 * i)) & 0xff;
                } else {
                    byte = (d1 >> (8 * (i - 4))) & 0xff;
                }
                if (s->transfer_active && !s->read_dir) {
                    if (i2c_send(s->bus, byte) == 0) {
                        ack |= BIT(i);
                    }
                }
            }
        }
        break;

    case SM0CTL1_MODE_STOP:
        if (s->transfer_active) {
            i2c_end_transfer(s->bus);
            s->transfer_active = false;
        }
        s->need_addr = false;
        s->read_dir = false;
        break;

    case SM0CTL1_MODE_READ_LAST:
    case SM0CTL1_MODE_READ: {
        uint32_t d0 = 0, d1 = 0;

        for (uint32_t i = 0; i < page_len; i++) {
            uint8_t byte = 0xff;

            if (s->transfer_active && s->read_dir) {
                byte = i2c_recv(s->bus);
            }
            if (i < 4) {
                d0 |= (uint32_t)byte << (8 * i);
            } else {
                d1 |= (uint32_t)byte << (8 * (i - 4));
            }
        }
        i2c_reg_write32(s, REG_SM0D0, d0);
        i2c_reg_write32(s, REG_SM0D1, d1);
        if (mode == SM0CTL1_MODE_READ_LAST &&
            s->transfer_active && s->read_dir) {
            i2c_nack(s->bus);
        }
        break;
    }

    default:
        break;
    }

    out = (val & ~(SM0CTL1_TRI | SM0CTL1_ACK_MASK)) |
          (ack << SM0CTL1_ACK_SHIFT);
    i2c_reg_write32(s, REG_SM0CTL1, out);
    i2c_reg_write32(s, REG_PINTST, 1);
}

static uint64_t airoha_i2c_read(void *opaque, hwaddr addr, unsigned size)
{
    AirohaI2cState *s = AIROHA_I2C(opaque);
    uint64_t val = 0;

    if (addr + size > AIROHA_I2C_MMIO_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-i2c: read out of range 0x%" HWADDR_PRIx
                      " size %u\n", addr, size);
        return 0;
    }

    for (unsigned i = 0; i < size; i++) {
        hwaddr off = addr + i;
        uint32_t reg = i2c_reg_read32(s, off & ~3);

        if ((off & ~3) == REG_SM0CTL0) {
            reg = (reg & ~SM0CTL0_RO) | 0x800c;
        }
        val |= (uint64_t)((reg >> ((off & 3) * 8)) & 0xff) << (8 * i);
    }
    return val;
}

static void airoha_i2c_write(void *opaque, hwaddr addr, uint64_t value,
                             unsigned size)
{
    AirohaI2cState *s = AIROHA_I2C(opaque);

    if (device_is_in_reset(DEVICE(s))) {
        return;
    }

    if (addr + size > AIROHA_I2C_MMIO_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-i2c: write out of range 0x%" HWADDR_PRIx
                      " size %u\n", addr, size);
        return;
    }

    if (size == 4 && !(addr & 3)) {
        uint32_t val = value;

        switch (addr) {
        case REG_SM0CTL0:
            if (!(val & SM0CTL0_EN) && s->transfer_active) {
                i2c_end_transfer(s->bus);
                s->transfer_active = false;
                s->need_addr = false;
                s->read_dir = false;
            }
            i2c_reg_write32(s, addr, (val & SM0CTL0_RW) | 0x800c);
            return;
        case REG_SM0CTL1:
            if (val & SM0CTL1_TRI) {
                i2c_exec_command(s, val);
            } else {
                i2c_reg_write32(s, addr,
                                (val & ~SM0CTL1_ACK_MASK) |
                                (i2c_reg_read32(s, addr) & SM0CTL1_ACK_MASK));
            }
            return;
        case REG_PINTCL:
            i2c_reg_write32(s, REG_PINTST,
                            i2c_reg_read32(s, REG_PINTST) & ~(val & 1));
            return;
        case REG_PINTST:
            return;
        default:
            i2c_reg_write32(s, addr, val);
            return;
        }
    }

    /* Apply byte enables through the same register semantics. */
    {
        hwaddr base = addr & ~3;
        unsigned shift = (addr & 3) * 8;
        uint32_t mask = ((1ULL << (size * 8)) - 1) << shift;
        uint32_t old = i2c_reg_read32(s, base);
        uint32_t val = value << shift;

        if (base != REG_PINTCL) {
            val = (old & ~mask) | (val & mask);
        }
        airoha_i2c_write(s, base, val, 4);
    }
}

static const MemoryRegionOps airoha_i2c_ops = {
    .read = airoha_i2c_read,
    .write = airoha_i2c_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void airoha_i2c_reset(DeviceState *dev)
{
    AirohaI2cState *s = AIROHA_I2C(dev);

    if (s->transfer_active) {
        i2c_end_transfer(s->bus);
    }
    memset(s->regs, 0, sizeof(s->regs));
    i2c_reg_write32(s, REG_SM0CTL0, 0x800c);
    s->transfer_active = false;
    s->need_addr = false;
    s->read_dir = false;
}

static void airoha_i2c_init(Object *obj)
{
    AirohaI2cState *s = AIROHA_I2C(obj);

    s->bus = i2c_init_bus(DEVICE(obj), "i2c");
    memory_region_init_io(&s->iomem, obj, &airoha_i2c_ops, s,
                          "airoha-i2c", AIROHA_I2C_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static void airoha_i2c_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, airoha_i2c_reset);
    dc->desc = "Airoha AN7581 I2C master";
}

static const TypeInfo airoha_i2c_info = {
    .name = TYPE_AIROHA_I2C,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AirohaI2cState),
    .instance_init = airoha_i2c_init,
    .class_init = airoha_i2c_class_init,
};

static void airoha_i2c_register_types(void)
{
    type_register_static(&airoha_i2c_info);
}

type_init(airoha_i2c_register_types)
