/*
 * Airoha AN7581 / EN7581 SPI-NAND flash interface (SNFI) controller
 *
 * The controller has two register windows: a SPI/SNAND FIFO control block
 * at 0x1fa10000 and an NFI DMA block at 0x1fa11000.  Linux's
 * spi-airoha-snfi driver uses the FIFO block in manual mode for command
 * and address phases, and the NFI block for DMA cache reads/writes.
 *
 * The model translates those register operations into transactions on an
 * internal SSI bus where the SPI-NAND flash model lives.  The Airoha SNFI
 * IP is not the MediaTek "IPM" SPI controller used on MT7981/MT7986, so
 * the register interface intentionally follows the Airoha driver rather
 * than the MediaTek one.
 *
 * Reset follows the Airoha SoC layout: the SFC_RST bit is RST_CTRL1 bit 18
 * (reset ID 41 in the EN7581 reset map), and the NFI block also has its own
 * software reset bit (NFI_CON.RST / FIFO_FLUSH).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/ssi/airoha-snfi.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "system/memory.h"

/* SPI/SNAND FIFO control block */
#define REG_SPI_CTRL_BASE                  0x0000
#define REG_SPI_CTRL_READ_MODE             0x0000
#define REG_SPI_CTRL_READ_IDLE_EN          0x0004
#define REG_SPI_CTRL_SIDLY                 0x0008
#define REG_SPI_CTRL_CSHEXT                0x000c
#define REG_SPI_CTRL_CSLEXT                0x0010
#define REG_SPI_CTRL_MTX_MODE_TOG          0x0014
#define REG_SPI_CTRL_RDCTL_FSM             0x0018
#define REG_SPI_CTRL_MACMUX_SEL            0x001c
#define REG_SPI_CTRL_MANUAL_EN             0x0020
#define REG_SPI_CTRL_OPFIFO_EMPTY          0x0024
#define REG_SPI_CTRL_OPFIFO_WDATA          0x0028
#define REG_SPI_CTRL_OPFIFO_FULL           0x002c
#define REG_SPI_CTRL_OPFIFO_WR             0x0030
#define REG_SPI_CTRL_DFIFO_FULL            0x0034
#define REG_SPI_CTRL_DFIFO_WDATA           0x0038
#define REG_SPI_CTRL_DFIFO_EMPTY           0x003c
#define REG_SPI_CTRL_DFIFO_RD              0x0040
#define REG_SPI_CTRL_DFIFO_RDATA           0x0044
#define REG_SPI_CTRL_DUMMY                 0x0080
#define REG_SPI_CTRL_PROBE_SEL             0x0088
#define REG_SPI_CTRL_INTERRUPT             0x0090
#define REG_SPI_CTRL_INTERRUPT_EN          0x0094
#define REG_SPI_CTRL_SI_CK_SEL             0x009c
#define REG_SPI_CTRL_SW_CFGNANDADDR_VAL    0x010c
#define REG_SPI_CTRL_SW_CFGNANDADDR_EN     0x0110
#define REG_SPI_CTRL_SFC_STRAP             0x0114
#define REG_SPI_CTRL_NFI2SPI_EN            0x0130

#define SPI_CTRL_MANUAL_EN                 BIT(0)
#define SPI_CTRL_OPFIFO_EMPTY              BIT(0)
#define SPI_CTRL_OPFIFO_FULL               BIT(0)
#define SPI_CTRL_DFIFO_FULL                BIT(0)
#define SPI_CTRL_DFIFO_EMPTY               BIT(0)
#define SPI_CTRL_DFIFO_RDATA               0xff
#define SPI_CTRL_OPFIFO_WR                 BIT(0)
#define SPI_CTRL_DFIFO_RD                  BIT(0)
#define SPI_CTRL_SFC_STRAP_DMA_EN          BIT(2)
#define SPI_CTRL_OPFIFO_OP_SHIFT           9
#define SPI_CTRL_OPFIFO_OP_MASK            0x1f
#define SPI_CTRL_OPFIFO_LEN_SHIFT          0
#define SPI_CTRL_OPFIFO_LEN_MASK           0x1ff

/* SNAND FIFO commands */
#define SNAND_FIFO_TX_BUSWIDTH_SINGLE      0x08
#define SNAND_FIFO_TX_BUSWIDTH_DUAL        0x09
#define SNAND_FIFO_TX_BUSWIDTH_QUAD        0x0a
#define SNAND_FIFO_RX_BUSWIDTH_SINGLE      0x0c
#define SNAND_FIFO_RX_BUSWIDTH_DUAL        0x0e
#define SNAND_FIFO_RX_BUSWIDTH_QUAD        0x0f
/* Enum order in the Linux driver: SPI_CHIP_SEL_HIGH = 0, _LOW = 1. */
#define SNAND_FIFO_CS_HIGH                 0x00
#define SNAND_FIFO_CS_LOW                  0x01

/* NFI block */
#define REG_SPI_NFI_CNFG                   0x0000
#define REG_SPI_NFI_PAGEFMT                0x0004
#define REG_SPI_NFI_CON                    0x0008
#define REG_SPI_NFI_INTR_EN                0x0010
#define REG_SPI_NFI_INTR                   0x0014
#define REG_SPI_NFI_CMD                    0x0020
#define REG_SPI_NFI_ADDR_NOB               0x0030
#define REG_SPI_NFI_STA                    0x0060
#define REG_SPI_NFI_FIFOSTA                0x0064
#define REG_SPI_NFI_STRADDR                0x0080
#define REG_SPI_NFI_STRADDR_HIGH           0x0088
#define REG_SPI_NFI_MASTERSTA              0x0224
#define REG_SPI_NFI_SECCUS_SIZE            0x022c
#define REG_SPI_NFI_RD_CTL2                0x0510
#define REG_SPI_NFI_RD_CTL3                0x0514
#define REG_SPI_NFI_PG_CTL1                0x0524
#define REG_SPI_NFI_PG_CTL2                0x0528
#define REG_SPI_NFI_NOR_PROG_ADDR          0x052c
#define REG_SPI_NFI_NOR_RD_ADDR            0x0534
#define REG_SPI_NFI_SNF_MISC_CTL           0x0538
#define REG_SPI_NFI_SNF_MISC_CTL2          0x053c
#define REG_SPI_NFI_SNF_STA_CTL1           0x0550
#define REG_SPI_NFI_SNF_STA_CTL2           0x0554
#define REG_SPI_NFI_SNF_NFI_CNFG           0x055c

#define SPI_NFI_FIFO_FLUSH                 BIT(0)
#define SPI_NFI_RST                        BIT(1)
#define SPI_NFI_RD_TRIG                    BIT(8)
#define SPI_NFI_WR_TRIG                    BIT(9)
#define SPI_NFI_READ_FROM_CACHE_DONE       BIT(25)
#define SPI_NFI_LOAD_TO_CACHE_DONE         BIT(26)
#define SPI_NFI_AHB_DONE                   BIT(6)

#define SPI_NFI_DATA_READ_CMD              0xff
#define SPI_NFI_READ_DATA_BYTE_NUM         0x1fff
#define SPI_NFI_PG_LOAD_CMD_MASK           0xff00
#define SPI_NFI_PG_LOAD_CMD_SHIFT          8
#define SPI_NFI_PROG_LOAD_BYTE_NUM_MASK    0x1fff0000
#define SPI_NFI_PROG_LOAD_BYTE_NUM_SHIFT   16
#define SPI_NFI_STRADDR_HIGH_MASK          0xf

static uint32_t snfi_reg_read32(const uint8_t *regs, hwaddr off)
{
    return ldl_le_p(regs + off);
}

static void snfi_reg_write32(uint8_t *regs, hwaddr off, uint32_t value)
{
    stl_le_p(regs + off, value);
}

static void snfi_set_cs(AirohaSnfiState *s, bool active)
{
    s->cs_active = active;
    /* The SSI peripheral uses active-low chip select. */
    qemu_set_irq(s->cs, active ? 0 : 1);
}

static void snfi_exec_fifo_op(AirohaSnfiState *s)
{
    uint32_t script = snfi_reg_read32(s->ctrl_regs, REG_SPI_CTRL_OPFIFO_WDATA);
    uint32_t op = (script >> SPI_CTRL_OPFIFO_OP_SHIFT) &
                  SPI_CTRL_OPFIFO_OP_MASK;
    uint32_t len = (script >> SPI_CTRL_OPFIFO_LEN_SHIFT) &
                   SPI_CTRL_OPFIFO_LEN_MASK;
    uint32_t i;

    switch (op) {
    case SNAND_FIFO_CS_LOW:
        snfi_set_cs(s, true);
        s->tx_left = 0;
        break;
    case SNAND_FIFO_CS_HIGH:
        s->tx_left = 0;
        snfi_set_cs(s, false);
        break;
    case SNAND_FIFO_TX_BUSWIDTH_SINGLE:
    case 0x11: /* Single-bit feature-address phase used by prplOS. */
    case SNAND_FIFO_TX_BUSWIDTH_DUAL:
    case SNAND_FIFO_TX_BUSWIDTH_QUAD:
        s->tx_left = len;
        break;
    case SNAND_FIFO_RX_BUSWIDTH_SINGLE:
    case SNAND_FIFO_RX_BUSWIDTH_DUAL:
    case SNAND_FIFO_RX_BUSWIDTH_QUAD:
        if (len > sizeof(s->rx_fifo)) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "airoha-snfi: RX FIFO op too large: %u\n", len);
            len = sizeof(s->rx_fifo);
        }
        for (i = 0; i < len; i++) {
            s->rx_fifo[i] = ssi_transfer(s->spi, 0xff);
        }
        s->rx_len = len;
        s->rx_pos = 0;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-snfi: unsupported OPFIFO op 0x%x len %u\n",
                      op, len);
        break;
    }
}

static void snfi_do_dma_read(AirohaSnfiState *s)
{
    uint32_t opcode = snfi_reg_read32(s->nfi_regs, REG_SPI_NFI_RD_CTL2) &
                      SPI_NFI_DATA_READ_CMD;
    uint32_t col = snfi_reg_read32(s->nfi_regs, REG_SPI_NFI_RD_CTL3);
    uint32_t len = snfi_reg_read32(s->nfi_regs, REG_SPI_NFI_SNF_MISC_CTL2) &
                   SPI_NFI_READ_DATA_BYTE_NUM;
    uint64_t dma_addr = snfi_reg_read32(s->nfi_regs, REG_SPI_NFI_STRADDR) |
                        ((uint64_t)(snfi_reg_read32(s->nfi_regs,
                                                    REG_SPI_NFI_STRADDR_HIGH) &
                                    SPI_NFI_STRADDR_HIGH_MASK) << 32);
    g_autofree uint8_t *buf = g_malloc0(MAX(len, 1));
    uint32_t i;

    snfi_set_cs(s, true);
    ssi_transfer(s->spi, opcode);
    ssi_transfer(s->spi, (col >> 8) & 0xff);
    ssi_transfer(s->spi, col & 0xff);
    ssi_transfer(s->spi, 0xff);          /* one dummy byte */
    for (i = 0; i < len; i++) {
        buf[i] = ssi_transfer(s->spi, 0xff);
    }
    snfi_set_cs(s, false);

    if (len) {
        if (dma_memory_write(&address_space_memory, dma_addr, buf, len,
                             MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            qemu_log_mask(LOG_GUEST_ERROR, "airoha-snfi: DMA write failed\n");
            return;
        }
    }

    snfi_reg_write32(s->nfi_regs, REG_SPI_NFI_SNF_STA_CTL1,
                     snfi_reg_read32(s->nfi_regs,
                                     REG_SPI_NFI_SNF_STA_CTL1) |
                     SPI_NFI_READ_FROM_CACHE_DONE);
    snfi_reg_write32(s->nfi_regs, REG_SPI_NFI_INTR,
                     snfi_reg_read32(s->nfi_regs, REG_SPI_NFI_INTR) |
                     SPI_NFI_AHB_DONE);
}

static void snfi_do_dma_write(AirohaSnfiState *s)
{
    uint32_t pg = snfi_reg_read32(s->nfi_regs, REG_SPI_NFI_PG_CTL1);
    uint32_t opcode = (pg & SPI_NFI_PG_LOAD_CMD_MASK) >>
                      SPI_NFI_PG_LOAD_CMD_SHIFT;
    uint32_t col = snfi_reg_read32(s->nfi_regs, REG_SPI_NFI_PG_CTL2);
    uint32_t misc = snfi_reg_read32(s->nfi_regs, REG_SPI_NFI_SNF_MISC_CTL2);
    uint32_t len = (misc & SPI_NFI_PROG_LOAD_BYTE_NUM_MASK) >>
                   SPI_NFI_PROG_LOAD_BYTE_NUM_SHIFT;
    uint64_t dma_addr = snfi_reg_read32(s->nfi_regs, REG_SPI_NFI_STRADDR) |
                        ((uint64_t)(snfi_reg_read32(s->nfi_regs,
                                                    REG_SPI_NFI_STRADDR_HIGH) &
                                    SPI_NFI_STRADDR_HIGH_MASK) << 32);
    g_autofree uint8_t *buf = g_malloc0(MAX(len, 1));
    uint32_t i;

    if (len) {
        if (dma_memory_read(&address_space_memory, dma_addr, buf, len,
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            qemu_log_mask(LOG_GUEST_ERROR, "airoha-snfi: DMA read failed\n");
            return;
        }
    }

    snfi_set_cs(s, true);
    ssi_transfer(s->spi, opcode);
    ssi_transfer(s->spi, (col >> 8) & 0xff);
    ssi_transfer(s->spi, col & 0xff);
    for (i = 0; i < len; i++) {
        ssi_transfer(s->spi, buf[i]);
    }
    snfi_set_cs(s, false);

    snfi_reg_write32(s->nfi_regs, REG_SPI_NFI_INTR,
                     snfi_reg_read32(s->nfi_regs, REG_SPI_NFI_INTR) |
                     SPI_NFI_AHB_DONE);
    snfi_reg_write32(s->nfi_regs, REG_SPI_NFI_SNF_STA_CTL1,
                     snfi_reg_read32(s->nfi_regs,
                                     REG_SPI_NFI_SNF_STA_CTL1) |
                     SPI_NFI_LOAD_TO_CACHE_DONE);
}

static uint64_t snfi_ctrl_read(void *opaque, hwaddr addr, unsigned size)
{
    AirohaSnfiState *s = AIROHA_SNFI(opaque);
    uint64_t val = 0;
    uint32_t reg;

    if (addr + size > AIROHA_SNFI_CTRL_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-snfi: ctrl read out of range 0x%" HWADDR_PRIx
                      " size %u\n", addr, size);
        return 0;
    }

    if (size == 4 && !(addr & 3)) {
        switch (addr) {
        case REG_SPI_CTRL_OPFIFO_WR:
        case REG_SPI_CTRL_DFIFO_RD:
            return 0; /* command strobes */
        case REG_SPI_CTRL_RDCTL_FSM:
            return 0;
        case REG_SPI_CTRL_OPFIFO_EMPTY:
            return SPI_CTRL_OPFIFO_EMPTY;
        case REG_SPI_CTRL_OPFIFO_FULL:
            return 0;
        case REG_SPI_CTRL_DFIFO_FULL:
            return 0;
        case REG_SPI_CTRL_DFIFO_EMPTY:
            return (s->rx_pos >= s->rx_len) ? SPI_CTRL_DFIFO_EMPTY : 0;
        case REG_SPI_CTRL_DFIFO_RDATA:
            reg = (s->rx_pos < s->rx_len) ? s->rx_fifo[s->rx_pos] : 0xff;
            return reg & SPI_CTRL_DFIFO_RDATA;
        case REG_SPI_CTRL_SFC_STRAP:
            return snfi_reg_read32(s->ctrl_regs, REG_SPI_CTRL_SFC_STRAP) |
                   SPI_CTRL_SFC_STRAP_DMA_EN;
        default:
            break;
        }
        return snfi_reg_read32(s->ctrl_regs, addr);
    }

    for (unsigned i = 0; i < size; i++) {
        val |= (uint64_t)s->ctrl_regs[addr + i] << (8 * i);
    }
    return val;
}

static void snfi_ctrl_write(void *opaque, hwaddr addr, uint64_t value,
                            unsigned size)
{
    AirohaSnfiState *s = AIROHA_SNFI(opaque);

    if (device_is_in_reset(DEVICE(s))) {
        return;
    }

    if (size < 4) {
        hwaddr base = addr & ~3;
        unsigned shift = (addr & 3) * 8;
        uint32_t mask = ((1ULL << (size * 8)) - 1) << shift;
        uint32_t old = snfi_reg_read32(s->ctrl_regs, base);

        if (base == REG_SPI_CTRL_OPFIFO_WR || base == REG_SPI_CTRL_DFIFO_RD) {
            old = 0;
        }
        snfi_ctrl_write(s, base, (old & ~mask) | ((value << shift) & mask), 4);
        return;
    }

    if (addr + size > AIROHA_SNFI_CTRL_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-snfi: ctrl write out of range 0x%" HWADDR_PRIx
                      " size %u\n", addr, size);
        return;
    }

    if (size == 4 && !(addr & 3)) {
        uint32_t val = value;

        switch (addr) {
        case REG_SPI_CTRL_OPFIFO_WDATA:
            snfi_reg_write32(s->ctrl_regs, addr, val);
            return;
        case REG_SPI_CTRL_OPFIFO_WR:
            if (val & SPI_CTRL_OPFIFO_WR) {
                snfi_exec_fifo_op(s);
            }
            return;
        case REG_SPI_CTRL_DFIFO_WDATA:
            if (s->tx_left) {
                ssi_transfer(s->spi, val & 0xff);
                s->tx_left--;
            }
            return;
        case REG_SPI_CTRL_DFIFO_RD:
            if ((val & SPI_CTRL_DFIFO_RD) && s->rx_pos < s->rx_len) {
                s->rx_pos++;
            }
            return;
        default:
            break;
        }
        snfi_reg_write32(s->ctrl_regs, addr, val);
        return;
    }

    for (unsigned i = 0; i < size; i++) {
        s->ctrl_regs[addr + i] = value >> (8 * i);
    }
}

static uint64_t snfi_nfi_read(void *opaque, hwaddr addr, unsigned size)
{
    AirohaSnfiState *s = AIROHA_SNFI(opaque);
    uint64_t val = 0;

    if (addr + size > AIROHA_SNFI_NFI_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-snfi: nfi read out of range 0x%" HWADDR_PRIx
                      " size %u\n", addr, size);
        return 0;
    }

    for (unsigned i = 0; i < size; i++) {
        val |= (uint64_t)s->nfi_regs[addr + i] << (8 * i);
    }
    if (addr < REG_SPI_NFI_INTR + 4 && addr + size > REG_SPI_NFI_INTR) {
        /* NFI_INTR is read-to-clear, unlike SNF_STA_CTL1's W1C bits. */
        for (unsigned i = 0; i < size; i++) {
            if (addr + i >= REG_SPI_NFI_INTR &&
                addr + i < REG_SPI_NFI_INTR + 4) {
                s->nfi_regs[addr + i] = 0;
            }
        }
    }
    return val;
}

static void snfi_nfi_write(void *opaque, hwaddr addr, uint64_t value,
                           unsigned size)
{
    AirohaSnfiState *s = AIROHA_SNFI(opaque);

    if (device_is_in_reset(DEVICE(s))) {
        return;
    }

    if (size < 4) {
        hwaddr base = addr & ~3;
        unsigned shift = (addr & 3) * 8;
        uint32_t mask = ((1ULL << (size * 8)) - 1) << shift;
        uint32_t old = snfi_reg_read32(s->nfi_regs, base);

        if (base == REG_SPI_NFI_INTR) {
            return;
        }
        if (base == REG_SPI_NFI_SNF_STA_CTL1) {
            old = 0;
        }
        snfi_nfi_write(s, base, (old & ~mask) | ((value << shift) & mask), 4);
        return;
    }

    if (addr + size > AIROHA_SNFI_NFI_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-snfi: nfi write out of range 0x%" HWADDR_PRIx
                      " size %u\n", addr, size);
        return;
    }

    if (size == 4 && !(addr & 3)) {
        uint32_t val = value;
        uint32_t old;

        switch (addr) {
        case REG_SPI_NFI_CON: {
            bool reset = val & (SPI_NFI_FIFO_FLUSH | SPI_NFI_RST);

            old = snfi_reg_read32(s->nfi_regs, REG_SPI_NFI_CON);
            if (reset) {
                snfi_reg_write32(s->nfi_regs, REG_SPI_NFI_INTR, 0);
                snfi_reg_write32(s->nfi_regs, REG_SPI_NFI_SNF_STA_CTL1, 0);
                val &= ~(SPI_NFI_FIFO_FLUSH | SPI_NFI_RST);
                old &= ~(SPI_NFI_FIFO_FLUSH | SPI_NFI_RST);
            }
            snfi_reg_write32(s->nfi_regs, REG_SPI_NFI_CON, val);
            if ((val & SPI_NFI_RD_TRIG) && !(old & SPI_NFI_RD_TRIG)) {
                snfi_do_dma_read(s);
            }
            if ((val & SPI_NFI_WR_TRIG) && !(old & SPI_NFI_WR_TRIG)) {
                snfi_do_dma_write(s);
            }
            return;
        }
        case REG_SPI_NFI_INTR:
            return;
        case REG_SPI_NFI_SNF_STA_CTL1:
            old = snfi_reg_read32(s->nfi_regs, REG_SPI_NFI_SNF_STA_CTL1);
            snfi_reg_write32(s->nfi_regs, REG_SPI_NFI_SNF_STA_CTL1,
                             old & ~(val & (SPI_NFI_READ_FROM_CACHE_DONE |
                                            SPI_NFI_LOAD_TO_CACHE_DONE)));
            return;
        default:
            break;
        }
        snfi_reg_write32(s->nfi_regs, addr, val);
        return;
    }

    for (unsigned i = 0; i < size; i++) {
        s->nfi_regs[addr + i] = value >> (8 * i);
    }
}

static const MemoryRegionOps snfi_ctrl_ops = {
    .read = snfi_ctrl_read,
    .write = snfi_ctrl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static const MemoryRegionOps snfi_nfi_ops = {
    .read = snfi_nfi_read,
    .write = snfi_nfi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void snfi_reset(DeviceState *dev)
{
    AirohaSnfiState *s = AIROHA_SNFI(dev);

    memset(s->ctrl_regs, 0, sizeof(s->ctrl_regs));
    memset(s->nfi_regs, 0, sizeof(s->nfi_regs));
    snfi_reg_write32(s->nfi_regs, REG_SPI_NFI_CNFG, 0x20);
    snfi_reg_write32(s->nfi_regs, REG_SPI_NFI_CMD, 0x45);
    s->tx_left = 0;
    s->rx_len = 0;
    s->rx_pos = 0;
    s->cs_active = false;
    snfi_set_cs(s, false);
}

static void snfi_init(Object *obj)
{
    AirohaSnfiState *s = AIROHA_SNFI(obj);

    memory_region_init_io(&s->ctrl_iomem, obj, &snfi_ctrl_ops, s,
                          "airoha-snfi.ctrl", AIROHA_SNFI_CTRL_SIZE);
    memory_region_init_io(&s->nfi_iomem, obj, &snfi_nfi_ops, s,
                          "airoha-snfi.nfi", AIROHA_SNFI_NFI_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->ctrl_iomem);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->nfi_iomem);
    s->spi = ssi_create_bus(DEVICE(obj), "spi");
    qdev_init_gpio_out_named(DEVICE(obj), &s->cs, "cs", 1);
}

static void snfi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, snfi_reset);
    dc->desc = "Airoha AN7581 SPI-NAND controller (SNFI)";
}

static const TypeInfo snfi_info = {
    .name = TYPE_AIROHA_SNFI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AirohaSnfiState),
    .instance_init = snfi_init,
    .class_init = snfi_class_init,
};

static void snfi_register_types(void)
{
    type_register_static(&snfi_info);
}

type_init(snfi_register_types)
