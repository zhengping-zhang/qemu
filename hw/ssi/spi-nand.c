/*
 * Generic SPI-NAND flash model
 *
 * Default chip: Winbond W25N01GV (128 MiB, 2048 + 64 bytes per page,
 * 64 pages per block, on-die ECC).
 *
 * Backing storage is a raw dump including OOB: each page is stored as
 * page_size + oob_size bytes, exactly like a programmer dump of the chip.
 *
 * The model implements the SPI-NAND command set used by Linux's spinand
 * driver (reset, read ID, get/set feature, page read/program/erase and
 * cache read/load).  The controller side is provided by the Airoha SNFI
 * model, which drives this flash over an internal SSI bus.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/ssi/spi-nand.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "system/block-backend.h"

#define CMD_RESET           0xff
#define CMD_GET_FEATURE     0x0f
#define CMD_GET_FEATURE2    0x05
#define CMD_SET_FEATURE     0x1f
#define CMD_SET_FEATURE2    0x01
#define CMD_READ_ID         0x9f
#define CMD_PAGE_READ       0x13
#define CMD_READ_CACHE      0x03
#define CMD_READ_CACHE_FAST 0x0b
#define CMD_READ_CACHE_X2   0x3b
#define CMD_READ_CACHE_X4   0x6b
#define CMD_READ_CACHE_DIO  0xbb
#define CMD_READ_CACHE_QIO  0xeb
#define CMD_WRITE_ENABLE    0x06
#define CMD_WRITE_DISABLE   0x04
#define CMD_PROG_LOAD       0x02
#define CMD_PROG_LOAD_X4    0x32
#define CMD_PROG_LOAD_RND   0x84
#define CMD_PROG_LOAD_RND_X4 0x34
#define CMD_PROG_EXEC       0x10
#define CMD_BLOCK_ERASE     0xd8

#define FEAT_PROT   0xa0
#define FEAT_CFG    0xb0
#define FEAT_STATUS 0xc0

#define STATUS_OIP  0x01
#define STATUS_WEL  0x02
#define STATUS_EFAIL 0x04
#define STATUS_PFAIL 0x08

#define CFG_BUF     0x08
#define CFG_ECC_EN  0x10
#define CFG_OTP_E   0x40

struct SpiNandState {
    SSIPeripheral parent_obj;

    BlockBackend *blk;
    uint8_t *storage;
    uint32_t page_size;
    uint32_t oob_size;
    uint32_t pages_per_block;
    uint32_t blocks;
    uint8_t id[8];
    uint32_t id_len;

    uint8_t *cache;     /* page_size + oob_size */
    uint8_t feat_prot, feat_cfg, feat_status;

    /* transaction state */
    uint8_t cmd;
    uint32_t pos;       /* byte index since CS assert */
    uint32_t addr;      /* collected address bytes */
    uint32_t col;
    uint8_t feat_addr;
};

static inline uint32_t raw_page_size(SpiNandState *s)
{
    return s->page_size + s->oob_size;
}

static uint64_t storage_size(SpiNandState *s)
{
    return (uint64_t)raw_page_size(s) * s->pages_per_block * s->blocks;
}

static bool spinand_write_range(SpiNandState *s, uint64_t off, uint64_t len,
                                const uint8_t *data)
{
    if (s->blk) {
        if (!blk_supports_write_perm(s->blk) ||
            blk_pwrite(s->blk, off, len, data, 0) < 0) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "spi-nand: write to backing file failed\n");
            return false;
        }
    }
    memcpy(s->storage + off, data, len);
    return true;
}

static void spinand_do_page_read(SpiNandState *s, uint32_t page)
{
    uint32_t page_count = s->pages_per_block * s->blocks;

    if (s->feat_cfg & CFG_OTP_E) {
        /* OTP pages are not modelled in detail; return erased data. */
        memset(s->cache, 0xff, raw_page_size(s));
        return;
    }
    if (page >= page_count) {
        memset(s->cache, 0xff, raw_page_size(s));
        return;
    }
    memcpy(s->cache, s->storage + (uint64_t)page * raw_page_size(s),
           raw_page_size(s));
    /* No bit errors are ever simulated: ECC status stays 0. */
    s->feat_status &= ~0x30;
}

static void spinand_do_program(SpiNandState *s, uint32_t page)
{
    uint32_t page_count = s->pages_per_block * s->blocks;
    uint64_t off;
    uint32_t i;
    g_autofree uint8_t *data = NULL;

    if (!(s->feat_status & STATUS_WEL)) {
        s->feat_status |= STATUS_PFAIL;
        return;
    }
    s->feat_status &= ~(STATUS_WEL | STATUS_PFAIL);
    if (page >= page_count) {
        s->feat_status |= STATUS_PFAIL;
        return;
    }
    off = (uint64_t)page * raw_page_size(s);
    data = g_malloc(raw_page_size(s));
    /* NAND programming can only clear bits. */
    for (i = 0; i < raw_page_size(s); i++) {
        data[i] = s->storage[off + i] & s->cache[i];
    }
    if (!spinand_write_range(s, off, raw_page_size(s), data)) {
        s->feat_status |= STATUS_PFAIL;
    }
}

static void spinand_do_erase(SpiNandState *s, uint32_t page)
{
    uint32_t block = page / s->pages_per_block;
    uint64_t off, len;
    g_autofree uint8_t *data = NULL;

    if (!(s->feat_status & STATUS_WEL)) {
        s->feat_status |= STATUS_EFAIL;
        return;
    }
    s->feat_status &= ~(STATUS_WEL | STATUS_EFAIL);
    if (block >= s->blocks) {
        s->feat_status |= STATUS_EFAIL;
        return;
    }
    len = (uint64_t)raw_page_size(s) * s->pages_per_block;
    off = (uint64_t)block * len;
    data = g_malloc(len);
    memset(data, 0xff, len);
    if (!spinand_write_range(s, off, len, data)) {
        s->feat_status |= STATUS_EFAIL;
    }
}

static uint8_t *spinand_feature_ptr(SpiNandState *s, uint8_t addr)
{
    switch (addr & 0xf0) {
    case FEAT_PROT:
        return &s->feat_prot;
    case FEAT_CFG:
        return &s->feat_cfg;
    case FEAT_STATUS:
        return &s->feat_status;
    default:
        return NULL;
    }
}

/* Number of address+dummy bytes following the opcode for cache reads */
static int spinand_read_cache_hdr_len(uint8_t cmd)
{
    switch (cmd) {
    case CMD_READ_CACHE_QIO:
        return 4;   /* 2 column + 2 dummy */
    default:
        return 3;   /* 2 column + 1 dummy */
    }
}

static uint32_t spinand_transfer(SSIPeripheral *dev, uint32_t val)
{
    SpiNandState *s = SPI_NAND(dev);
    uint32_t pos = s->pos++;
    uint8_t *f;
    uint32_t ret = 0xff;

    if (pos == 0) {
        s->cmd = val;
        s->addr = 0;
        switch (s->cmd) {
        case CMD_RESET:
            s->feat_status = 0;
            s->feat_cfg = (s->feat_cfg & ~CFG_OTP_E) | CFG_ECC_EN | CFG_BUF;
            break;
        case CMD_WRITE_ENABLE:
            s->feat_status |= STATUS_WEL;
            break;
        case CMD_WRITE_DISABLE:
            s->feat_status &= ~STATUS_WEL;
            break;
        case CMD_PROG_LOAD:
        case CMD_PROG_LOAD_X4:
            memset(s->cache, 0xff, raw_page_size(s));
            break;
        }
        return 0xff;
    }

    switch (s->cmd) {
    case CMD_READ_ID:
        /* one dummy/address byte, then the ID bytes (repeating) */
        if (pos == 1) {
            return 0x00;
        }
        return s->id[(pos - 2) % s->id_len];

    case CMD_GET_FEATURE:
    case CMD_GET_FEATURE2:
        if (pos == 1) {
            s->feat_addr = val;
            return 0xff;
        }
        f = spinand_feature_ptr(s, s->feat_addr);
        return f ? *f : 0x00;

    case CMD_SET_FEATURE:
    case CMD_SET_FEATURE2:
        if (pos == 1) {
            s->feat_addr = val;
        } else if (pos == 2) {
            f = spinand_feature_ptr(s, s->feat_addr);
            if (f && f != &s->feat_status) {
                *f = val;
            }
        }
        return 0xff;

    case CMD_PAGE_READ:
    case CMD_PROG_EXEC:
    case CMD_BLOCK_ERASE:
        if (pos <= 3) {
            s->addr = (s->addr << 8) | (val & 0xff);
        }
        if (pos == 3) {
            uint32_t page = s->addr & 0xffffff;
            if (s->cmd == CMD_PAGE_READ) {
                spinand_do_page_read(s, page);
            } else if (s->cmd == CMD_PROG_EXEC) {
                spinand_do_program(s, page);
            } else {
                spinand_do_erase(s, page);
            }
        }
        return 0xff;

    case CMD_READ_CACHE:
    case CMD_READ_CACHE_FAST:
    case CMD_READ_CACHE_X2:
    case CMD_READ_CACHE_X4:
    case CMD_READ_CACHE_DIO:
    case CMD_READ_CACHE_QIO:
        if (pos <= 2) {
            s->addr = (s->addr << 8) | (val & 0xff);
            if (pos == 2) {
                /* 12-bit column, ignore plane select / wrap bits */
                s->col = s->addr & 0xfff;
            }
            return 0xff;
        }
        if (pos <= spinand_read_cache_hdr_len(s->cmd)) {
            return 0xff;    /* dummy */
        }
        if (s->col < raw_page_size(s)) {
            ret = s->cache[s->col];
        }
        s->col++;
        return ret;

    case CMD_PROG_LOAD:
    case CMD_PROG_LOAD_X4:
    case CMD_PROG_LOAD_RND:
    case CMD_PROG_LOAD_RND_X4:
        if (pos <= 2) {
            s->addr = (s->addr << 8) | (val & 0xff);
            if (pos == 2) {
                s->col = s->addr & 0xfff;
            }
            return 0xff;
        }
        if (s->col < raw_page_size(s)) {
            s->cache[s->col] = val;
        }
        s->col++;
        return 0xff;

    default:
        if (pos == 1) {
            qemu_log_mask(LOG_UNIMP, "spi-nand: unknown command 0x%02x\n",
                          s->cmd);
        }
        return 0xff;
    }
}

static int spinand_set_cs(SSIPeripheral *dev, bool select)
{
    SpiNandState *s = SPI_NAND(dev);

    if (select) {
        s->pos = 0;
    }
    return 0;
}

static void spinand_realize(SSIPeripheral *dev, Error **errp)
{
    SpiNandState *s = SPI_NAND(dev);
    uint64_t size;

    if (!s->page_size || !s->oob_size || !s->pages_per_block || !s->blocks) {
        error_setg(errp, "spi-nand: geometry properties must be non-zero");
        return;
    }
    if (s->page_size > UINT32_MAX - s->oob_size ||
        (uint64_t)s->pages_per_block * s->blocks > 0x1000000ULL ||
        storage_size(s) > SIZE_MAX) {
        error_setg(errp, "spi-nand: geometry exceeds addressable storage");
        return;
    }
    if (!s->id_len || s->id_len > sizeof(s->id)) {
        error_setg(errp, "spi-nand: id-len must be between 1 and %zu",
                   sizeof(s->id));
        return;
    }

    size = storage_size(s);
    if (s->blk) {
        int64_t blen;
        uint64_t perm = BLK_PERM_CONSISTENT_READ |
                        (blk_supports_write_perm(s->blk) ? BLK_PERM_WRITE : 0);

        if (blk_set_perm(s->blk, perm, BLK_PERM_ALL, errp) < 0) {
            return;
        }
        blen = blk_getlength(s->blk);
        if (blen < 0) {
            error_setg(errp, "spi-nand: cannot get backing file size");
            return;
        }
        if ((uint64_t)blen != size) {
            error_setg(errp,
                       "spi-nand: backing file must be exactly %" PRIu64
                       " bytes (raw dump with OOB: %u pages x (%u+%u)), got %"
                       PRId64, size, s->pages_per_block * s->blocks,
                       s->page_size, s->oob_size, blen);
            return;
        }
    }

    s->storage = g_try_malloc(size);
    if (!s->storage) {
        error_setg(errp, "spi-nand: cannot allocate flash storage");
        return;
    }
    s->cache = g_malloc(raw_page_size(s));
    memset(s->storage, 0xff, size);
    memset(s->cache, 0xff, raw_page_size(s));

    if (s->blk && blk_pread(s->blk, 0, size, s->storage, 0) < 0) {
        error_setg(errp, "spi-nand: failed to read backing file");
        return;
    }

    s->feat_prot = 0x7c;
    s->feat_cfg = CFG_ECC_EN | CFG_BUF;
    s->feat_status = 0;
    s->pos = 0;
}

static void spinand_reset(DeviceState *dev)
{
    SpiNandState *s = SPI_NAND(dev);

    s->feat_prot = 0x7c;    /* all blocks locked after power on */
    s->feat_cfg = CFG_ECC_EN | CFG_BUF;
    s->feat_status = 0;
    s->pos = 0;
    s->cmd = 0;
    s->addr = 0;
    s->col = 0;
    if (s->cache) {
        memset(s->cache, 0xff, raw_page_size(s));
    }
}

static const Property spinand_props[] = {
    DEFINE_PROP_DRIVE("drive", SpiNandState, blk),
    DEFINE_PROP_UINT32("page-size", SpiNandState, page_size, 2048),
    DEFINE_PROP_UINT32("oob-size", SpiNandState, oob_size, 64),
    DEFINE_PROP_UINT32("pages-per-block", SpiNandState, pages_per_block, 64),
    DEFINE_PROP_UINT32("blocks", SpiNandState, blocks, 1024),
    DEFINE_PROP_UINT8("id0", SpiNandState, id[0], 0xef),
    DEFINE_PROP_UINT8("id1", SpiNandState, id[1], 0xaa),
    DEFINE_PROP_UINT8("id2", SpiNandState, id[2], 0x21),
    DEFINE_PROP_UINT8("id3", SpiNandState, id[3], 0x00),
    DEFINE_PROP_UINT8("id4", SpiNandState, id[4], 0x00),
    DEFINE_PROP_UINT8("id5", SpiNandState, id[5], 0x00),
    DEFINE_PROP_UINT8("id6", SpiNandState, id[6], 0x00),
    DEFINE_PROP_UINT8("id7", SpiNandState, id[7], 0x00),
    DEFINE_PROP_UINT32("id-len", SpiNandState, id_len, 3),
};

static void spinand_finalize(Object *obj)
{
    SpiNandState *s = SPI_NAND(obj);

    g_free(s->storage);
    g_free(s->cache);
}

static void spinand_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SSIPeripheralClass *k = SSI_PERIPHERAL_CLASS(klass);

    k->realize = spinand_realize;
    k->transfer = spinand_transfer;
    k->set_cs = spinand_set_cs;
    k->cs_polarity = SSI_CS_LOW;
    device_class_set_legacy_reset(dc, spinand_reset);
    device_class_set_props(dc, spinand_props);
    dc->desc = "SPI-NAND flash";
}

static const TypeInfo spinand_info = {
    .name = TYPE_SPI_NAND,
    .parent = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(SpiNandState),
    .instance_finalize = spinand_finalize,
    .class_init = spinand_class_init,
};

static void spinand_register_types(void)
{
    type_register_static(&spinand_info);
}

type_init(spinand_register_types)
