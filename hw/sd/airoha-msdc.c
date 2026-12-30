/*
 * Airoha AN7581 / EN7581 MSDC SD/MMC host controller
 *
 * This is the MediaTek MSDC IP block used by the stock Linux mtk-sd
 * driver with the "mediatek,mt7622-mmc" compatible (and by the AN7581
 * device tree).  The model covers what Linux uses: commands with
 * R1/R1b/R2/R3 responses, auto CMD23 / CMD12, PIO through the FIFO, and
 * descriptor DMA (GPD + BD chain).  Timing, sampling and tuning registers
 * are plain storage: the emulated card is always in sync.
 *
 * Airoha integration differences:
 *  - MSDC0 is at 0x1fa0e000 with GIC SPI 170.
 *  - The controller reset is EN7581_EMMC_RST in SCU RST_CTRL2 bit 25
 *    (the reset ID is 23 in airoha,en7581-reset.h).  In addition the IP
 *    keeps the internal MSDC_CFG.RST and MSDC_FIFOCS.CLR software resets.
 *  - The eMMC source clock is EN7581_CLK_EMMC (200/150 MHz) and the
 *    second register window at 0x1fa0c000 is only used by the mt7986+
 *    "top base" variant and by the AN7581 prplOS driver.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/sd/airoha-msdc.h"
#include "system/address-spaces.h"
#include "system/dma.h"

#define MSDC_CFG        0x00
#define MSDC_IOCON      0x04
#define MSDC_PS         0x08
#define MSDC_INT        0x0c
#define MSDC_INTEN      0x10
#define MSDC_FIFOCS     0x14
#define MSDC_TXDATA     0x18
#define MSDC_RXDATA     0x1c
#define SDC_CFG         0x30
#define SDC_CMD         0x34
#define SDC_ARG         0x38
#define SDC_STS         0x3c
#define SDC_RESP0       0x40
#define SDC_BLK_NUM     0x50
#define SDC_ACMD_RESP   0x80
#define DMA_SA_H4BIT    0x8c
#define MSDC_DMA_SA     0x90
#define MSDC_DMA_CA     0x94
#define MSDC_DMA_CTRL   0x98
#define MSDC_DMA_CFG    0x9c
#define MSDC_DMA_LENGTH 0xa8

#define CFG_RST         BIT(2)
#define CFG_PIO         BIT(3)
#define CFG_CKSTB       BIT(7)

#define INT_ACMDRDY     BIT(3)
#define INT_ACMDTMO     BIT(4)
#define INT_CMDRDY      BIT(8)
#define INT_CMDTMO      BIT(9)
#define INT_XFER_COMPL  BIT(12)
#define INT_DMA_DONE    BIT(13)
#define INT_DATTO       BIT(14)
#define INT_BD_CS_ERR   BIT(17)
#define INT_GPD_CS_ERR  BIT(18)
#define INT_DMA_EMPTY   BIT(6)

#define FIFOCS_CLR      BIT(31)
#define FIFO_SIZE       128

#define DMA_CTRL_START  BIT(0)
#define DMA_CTRL_STOP   BIT(1)

#define GPD_BDP         BIT(1)
#define BD_EOL          BIT(0)

static void msdc_update_irq(AirohaMsdcState *s)
{
    qemu_set_irq(s->irq,
                 !!(s->regs[MSDC_INT / 4] & s->regs[MSDC_INTEN / 4]));
}

static void msdc_raise(AirohaMsdcState *s, uint32_t bits)
{
    s->regs[MSDC_INT / 4] |= bits;
    msdc_update_irq(s);
}

/* send one command; false: no response (timeout) */
static bool msdc_command(AirohaMsdcState *s, uint8_t cmd, uint32_t arg,
                         int rsptyp, uint32_t *resp_out)
{
    SDRequest req = { .cmd = cmd, .arg = arg };
    uint8_t resp[16];
    size_t rlen = sdbus_do_command(&s->sdbus, &req, resp, sizeof(resp));

    if (rsptyp == 0) {
        return true;
    }
    if (rsptyp == 2) {                  /* R2: 136 bits */
        if (rlen != 16) {
            return false;
        }
        for (int i = 0; i < 4; i++) {
            resp_out[i] = ldl_be_p(&resp[12 - 4 * i]);
        }
        return true;
    }
    if (rlen != 4) {
        return false;
    }
    resp_out[0] = ldl_be_p(resp);
    return true;
}

static void msdc_auto_stop(AirohaMsdcState *s)
{
    uint32_t r[4];

    if (!s->auto_stop) {
        return;
    }
    s->auto_stop = false;
    if (msdc_command(s, 12, 0, 7, r)) {
        s->regs[SDC_ACMD_RESP / 4] = r[0];
        msdc_raise(s, INT_ACMDRDY);
    } else {
        msdc_raise(s, INT_ACMDTMO);
    }
}

static void msdc_xfer_done(AirohaMsdcState *s)
{
    msdc_auto_stop(s);
    msdc_raise(s, INT_XFER_COMPL);
}

/*
 * SDC_CMD: vol_swt << 30 | auto_cmd << 28 | blklen << 16 | stop << 14 |
 * rw << 13 | dtype << 11 | rsptyp << 7 | opcode
 */
static void msdc_start_command(AirohaMsdcState *s, uint32_t raw)
{
    uint8_t cmd = raw & 0x3f;
    int rsptyp = (raw >> 7) & 7;
    int dtype = (raw >> 11) & 3;
    int autocmd = (raw >> 28) & 3;
    uint32_t blklen = (raw >> 16) & 0xfff;
    uint32_t blocks = s->regs[SDC_BLK_NUM / 4];
    uint32_t r[4] = { 0 };

    s->xfer_left = 0;
    s->auto_stop = false;
    if (autocmd == 2 && dtype) {        /* auto CMD23: block count first */
        if (msdc_command(s, 23, blocks, 1, r)) {
            s->regs[SDC_ACMD_RESP / 4] = r[0];
            msdc_raise(s, INT_ACMDRDY);
        } else {
            msdc_raise(s, INT_ACMDTMO);
        }
    }
    if (!msdc_command(s, cmd, s->regs[SDC_ARG / 4], rsptyp, r)) {
        qemu_log_mask(LOG_GUEST_ERROR, "airoha-msdc: CMD%u arg 0x%x: no "
                      "response\n", cmd, s->regs[SDC_ARG / 4]);
        msdc_raise(s, INT_CMDTMO);
        return;
    }
    for (int i = 0; i < 4; i++) {
        s->regs[SDC_RESP0 / 4 + i] = r[i];
    }
    if (dtype) {
        if (!blklen) {
            blklen = 0x200;
        }
        s->xfer_left = blklen * (dtype == 1 ? 1 : MAX(blocks, 1));
        s->xfer_write = raw & BIT(13);
        s->auto_stop = autocmd == 1;
    }
    msdc_raise(s, INT_CMDRDY);
}

/*
 * Linux: one GPD with BDP set points at a chain of BDs, each a buffer
 * (address with 4 high bits in bd_info[31:28], length in [23:0]).
 */
static bool msdc_descriptor_valid(AirohaMsdcState *s, const void *data)
{
    const uint8_t *bytes = data;
    unsigned len = (s->regs[MSDC_DMA_CFG / 4] & BIT(16)) ? 12 : 16;
    uint8_t sum = 0;

    if (!(s->regs[MSDC_DMA_CFG / 4] & BIT(1))) {
        return true;
    }
    for (unsigned i = 0; i < len; i++) {
        sum += bytes[i];
    }
    return sum == 0xff;
}

static void msdc_dma_start(AirohaMsdcState *s)
{
    uint64_t gpd = ((uint64_t)(s->regs[DMA_SA_H4BIT / 4] & 0xf) << 32) |
                   s->regs[MSDC_DMA_SA / 4];
    uint32_t g[4], b[4];
    uint64_t bd;
    uint8_t buf[4096];
    int guard = 4096;

    if (!(s->regs[MSDC_DMA_CTRL / 4] & BIT(8))) {
        uint32_t left = MIN(s->regs[MSDC_DMA_LENGTH / 4], s->xfer_left);

        if (!left) {
            goto dma_error;
        }
        while (left) {
            uint32_t len = MIN(left, sizeof(buf));

            if (s->xfer_write) {
                if (dma_memory_read(&address_space_memory, gpd, buf, len,
                                    MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
                    goto dma_error;
                }
                sdbus_write_data(&s->sdbus, buf, len);
            } else {
                sdbus_read_data(&s->sdbus, buf, len);
                if (dma_memory_write(&address_space_memory, gpd, buf, len,
                                     MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
                    goto dma_error;
                }
            }
            gpd += len;
            left -= len;
            s->xfer_left -= len;
        }
        s->regs[MSDC_DMA_CA / 4] = gpd;
        msdc_raise(s, INT_DMA_DONE);
        if (!s->xfer_left) {
            msdc_xfer_done(s);
        }
        return;
    }

    if (dma_memory_read(&address_space_memory, gpd, g, sizeof(g),
                        MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        goto dma_error;
    }
    if (!(le32_to_cpu(g[0]) & BIT(0))) {
        msdc_raise(s, INT_DMA_EMPTY);
        return;
    }
    if (!msdc_descriptor_valid(s, g)) {
        msdc_raise(s, INT_GPD_CS_ERR);
        return;
    }
    for (int i = 0; i < 4; i++) {
        g[i] = le32_to_cpu(g[i]);
    }
    if (!(g[0] & GPD_BDP)) {
        qemu_log_mask(LOG_UNIMP, "airoha-msdc: GPD without BDs\n");
        goto dma_error;
    }
    bd = ((uint64_t)((g[0] >> 28) & 0xf) << 32) | g[2];
    while (s->xfer_left && guard--) {
        uint64_t addr;
        uint32_t len;

        if (dma_memory_read(&address_space_memory, bd, b, sizeof(b),
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            goto dma_error;
        }
        if (!msdc_descriptor_valid(s, b)) {
            msdc_raise(s, INT_BD_CS_ERR);
            return;
        }
        for (int i = 0; i < 4; i++) {
            b[i] = le32_to_cpu(b[i]);
        }
        addr = ((uint64_t)((b[0] >> 28) & 0xf) << 32) | b[2];
        len = MIN(b[3] & 0xffffff, s->xfer_left);
        if (!len) {
            goto dma_error;
        }
        while (len) {
            uint32_t n = MIN(len, sizeof(buf));

            if (s->xfer_write) {
                if (dma_memory_read(&address_space_memory, addr, buf, n,
                                    MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
                    goto dma_error;
                }
                sdbus_write_data(&s->sdbus, buf, n);
            } else {
                sdbus_read_data(&s->sdbus, buf, n);
                if (dma_memory_write(&address_space_memory, addr, buf, n,
                                     MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
                    goto dma_error;
                }
            }
            addr += n;
            len -= n;
            s->xfer_left -= n;
        }
        if (b[0] & BD_EOL) {
            break;
        }
        bd = ((uint64_t)((b[0] >> 24) & 0xf) << 32) | b[1];
    }
    if (s->xfer_left) {
        goto dma_error;
    }
    g[0] = cpu_to_le32(g[0] & ~BIT(0)); /* release GPD ownership */
    if (dma_memory_write(&address_space_memory, gpd, g, sizeof(g[0]),
                         MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        goto dma_error;
    }
    msdc_raise(s, INT_DMA_DONE);
    msdc_xfer_done(s);
    return;

dma_error:
    qemu_log_mask(LOG_GUEST_ERROR, "airoha-msdc: incomplete DMA transfer\n");
    s->xfer_left = 0;
    s->auto_stop = false;
    msdc_raise(s, INT_DATTO);
}

static void msdc_reset_fifo(AirohaMsdcState *s)
{
    s->xfer_left = 0;
    s->xfer_write = false;
    s->auto_stop = false;
}

static void msdc_reset_cfg(AirohaMsdcState *s)
{
    msdc_reset_fifo(s);
    s->regs[MSDC_INT / 4] = 0;
    msdc_update_irq(s);
}

static uint64_t msdc_read(void *opaque, hwaddr addr, unsigned size)
{
    AirohaMsdcState *s = opaque;
    uint32_t v;

    if (addr + size > AIROHA_MSDC_MMIO_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-msdc: read out of range 0x%" HWADDR_PRIx
                      " size %u\n", addr, size);
        return 0;
    }
    v = s->regs[(addr & ~3) / 4];

    switch (addr & ~3) {
    case MSDC_CFG:
        v = (v & ~CFG_RST) | CFG_CKSTB;
        break;
    case MSDC_PS:   /* DAT0..7 and CMD high: card not busy */
        v = (v & 0xffff) | (0xff << 16) | BIT(24);
        break;
    case MSDC_FIFOCS:
        if (s->xfer_left && !s->xfer_write &&
            (s->regs[MSDC_CFG / 4] & CFG_PIO)) {
            v = MIN(s->xfer_left, FIFO_SIZE);
        } else {
            v = 0;
        }
        break;
    case MSDC_RXDATA: {
        uint8_t data[4] = { 0 };
        uint32_t n = MIN(size, s->xfer_left);

        if (s->xfer_write || !n) {
            return 0;
        }
        sdbus_read_data(&s->sdbus, data, n);
        s->xfer_left -= n;
        if (!s->xfer_left) {
            msdc_xfer_done(s);
        }
        return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
               ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
    }
    case SDC_STS:
        return 0;
    case MSDC_DMA_CFG:          /* synchronous DMA is not active */
        v &= ~BIT(0);
        break;
    case MSDC_DMA_CTRL:
        v &= ~(DMA_CTRL_START | DMA_CTRL_STOP);
        break;
    }

    if (size < 4) {
        v = (v >> ((addr & 3) * 8)) & ((1ULL << (size * 8)) - 1);
    }
    return v;
}

static void msdc_write(void *opaque, hwaddr addr, uint64_t val,
                       unsigned size)
{
    AirohaMsdcState *s = opaque;
    uint32_t v = val;
    hwaddr a;

    if (device_is_in_reset(DEVICE(s))) {
        return;
    }

    if (addr + size > AIROHA_MSDC_MMIO_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-msdc: write out of range 0x%" HWADDR_PRIx
                      " size %u\n", addr, size);
        return;
    }
    a = addr & ~3;
    if (size < 4) {
        uint32_t sh = (addr & 3) * 8;
        uint32_t mask = ((1ULL << (size * 8)) - 1) << sh;

        v = (v << sh) & mask;
        if (a != MSDC_INT && a != MSDC_TXDATA) {
            v |= s->regs[a / 4] & ~mask;
        }
    }

    switch (a) {
    case MSDC_CFG:
        if (v & CFG_RST) {
            msdc_reset_cfg(s);
        }
        s->regs[a / 4] = v & ~CFG_RST;
        return;
    case MSDC_INT:      /* write 1 to clear */
        s->regs[a / 4] &= ~v;
        msdc_update_irq(s);
        return;
    case MSDC_INTEN:
        s->regs[a / 4] = v;
        msdc_update_irq(s);
        return;
    case MSDC_FIFOCS:
        if (v & FIFOCS_CLR) {
            msdc_reset_fifo(s);
        }
        return;
    case MSDC_TXDATA: {
        uint8_t data[4];
        uint32_t n = MIN(size, s->xfer_left);

        if (!s->xfer_write || !n) {
            return;
        }
        for (uint32_t i = 0; i < n; i++) {
            data[i] = (v >> (8 * i)) & 0xff;
        }
        sdbus_write_data(&s->sdbus, data, n);
        s->xfer_left -= n;
        if (!s->xfer_left) {
            msdc_xfer_done(s);
        }
        return;
    }
    case SDC_CMD:
        s->regs[a / 4] = v;
        msdc_start_command(s, v);
        return;
    case MSDC_DMA_CTRL:
        s->regs[a / 4] = v & ~(DMA_CTRL_START | DMA_CTRL_STOP);
        if ((v & DMA_CTRL_START) && s->xfer_left) {
            msdc_dma_start(s);
        }
        return;
    }
    s->regs[a / 4] = v;
}

static const MemoryRegionOps msdc_ops = {
    .read = msdc_read,
    .write = msdc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static uint64_t msdc_top_read(void *opaque, hwaddr addr, unsigned size)
{
    AirohaMsdcState *s = opaque;
    uint32_t v;

    if (addr + size > AIROHA_MSDC_TOP_SIZE || size > 4) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-msdc: top read out of range 0x%" HWADDR_PRIx
                      " size %u\n", addr, size);
        return 0;
    }
    v = s->top_regs[(addr & ~3) / 4];
    if (size < 4) {
        v = (v >> ((addr & 3) * 8)) & ((1ULL << (size * 8)) - 1);
    }
    return v;
}

static void msdc_top_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    AirohaMsdcState *s = opaque;
    uint32_t v = val;
    hwaddr a;

    if (device_is_in_reset(DEVICE(s))) {
        return;
    }

    if (addr + size > AIROHA_MSDC_TOP_SIZE || size > 4) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-msdc: top write out of range 0x%" HWADDR_PRIx
                      " size %u\n", addr, size);
        return;
    }
    a = addr & ~3;
    if (size < 4) {
        uint32_t sh = (addr & 3) * 8;
        uint32_t m = ((1ULL << (size * 8)) - 1) << sh;

        v = (s->top_regs[a / 4] & ~m) | ((v << sh) & m);
    }
    s->top_regs[a / 4] = v;
}

static const MemoryRegionOps msdc_top_ops = {
    .read = msdc_top_read,
    .write = msdc_top_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void msdc_reset(DeviceState *dev)
{
    AirohaMsdcState *s = AIROHA_MSDC(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->top_regs, 0, sizeof(s->top_regs));
    s->regs[MSDC_CFG / 4] = 0x02000099;
    s->regs[MSDC_DMA_CTRL / 4] = 0x6008;
    s->regs[MSDC_DMA_CFG / 4] = 4;
    msdc_reset_fifo(s);
    qemu_irq_lower(s->irq);
}

static void msdc_init(Object *obj)
{
    AirohaMsdcState *s = AIROHA_MSDC(obj);

    qbus_init(&s->sdbus, sizeof(s->sdbus), TYPE_SD_BUS, DEVICE(obj),
              "sd-bus");
    memory_region_init_io(&s->iomem, obj, &msdc_ops, s, "airoha-msdc",
                          AIROHA_MSDC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    memory_region_init_io(&s->top_iomem, obj, &msdc_top_ops, s,
                          "airoha-msdc-top", AIROHA_MSDC_TOP_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->top_iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static void msdc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, msdc_reset);
    dc->desc = "Airoha AN7581 MSDC SD/eMMC host";
}

static const TypeInfo msdc_info = {
    .name = TYPE_AIROHA_MSDC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AirohaMsdcState),
    .instance_init = msdc_init,
    .class_init = msdc_class_init,
};

static void msdc_register_types(void)
{
    type_register_static(&msdc_info);
}

type_init(msdc_register_types)
