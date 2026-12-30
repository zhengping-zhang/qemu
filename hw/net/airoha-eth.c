/*
 * Airoha AN7581 / EN7581 frame engine, QDMA and GDM1 conduit
 *
 * Minimal model for the stock Linux airoha_eth driver:
 *   - FE register file (0x1fb50000, 0x2600 bytes)
 *   - QDMA0/QDMA1 register file (0x1fb54000 / 0x1fb56000, 0x2000 bytes)
 *   - TX descriptor rings (32 rings per QDMA, 1024 x 32 byte descriptors)
 *   - RX descriptor rings (32 rings per QDMA)
 *   - GDM1 connected to the switch CPU port (port 6)
 *
 * IPv4 PPE flow processing is implemented in airoha-ppe.c. NPU firmware
 * execution and QoS scheduling are not modelled.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/net/airoha-eth.h"
#include "hw/net/airoha-gsw.h"
#include "hw/core/qdev-properties.h"
#include "net/checksum.h"
#include "net/eth.h"
#include "qapi/error.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "system/memory.h"

#define FE_MMIO_SIZE        0x3000
#define QDMA_MMIO_SIZE      0x2000

#define FE_REG_MC_VLAN_CFG        0x2104

#define QDMA_DESC_WORDS           8
#define QDMA_DESC_SIZE            (QDMA_DESC_WORDS * 4)

#define QDMA_REG_GLOBAL_CFG       0x0004
#define QDMA_GLOBAL_TX_EN         BIT(0)
#define QDMA_GLOBAL_TX_BUSY       BIT(1)
#define QDMA_GLOBAL_RX_EN         BIT(2)
#define QDMA_GLOBAL_RX_BUSY       BIT(3)
#define QDMA_GLOBAL_RESET         BIT(23)
#define QDMA_GLOBAL_RESET_DONE    BIT(22)
#define QDMA_GLOBAL_CHECK_DONE    BIT(7)
#define QDMA_GLOBAL_TX_WB_DONE    BIT(6)
#define QDMA_GLOBAL_RX_2B_OFFSET  BIT(31)

#define QDMA_REG_LMGR_INIT_CFG    0x1000

#define QDMA_TRTCM_BLOCK_SIZE     0x10
#define QDMA_TRTCM_PARAM_CFG_OFF  0x4
#define QDMA_TRTCM_DATA_LO_OFF    0x8
#define QDMA_TRTCM_DATA_HI_OFF    0xc
#define QDMA_TRTCM_RW_CMD         BIT(31)
#define QDMA_TRTCM_RW_DONE        BIT(30)

/* TX descriptor control bits */
#define QDMA_DESC_DONE            BIT(31)
#define QDMA_DESC_MORE            BIT(29)
#define QDMA_DESC_LEN_MASK        0xffff

/* TX message 0 bits */
#define QDMA_TXMSG_SP_TAG_SHIFT   14
#define QDMA_TXMSG_SP_TAG_MASK    0xffff
#define QDMA_TXMSG_ICO            BIT(13)
#define QDMA_TXMSG_UCO            BIT(12)
#define QDMA_TXMSG_TCO            BIT(11)
#define QDMA_TXMSG_TSO            BIT(10)

/* TX message 1 bits */
#define QDMA_TXMSG_FPORT_SHIFT    20
#define QDMA_TXMSG_FPORT_MASK     0xf

/* RX message 0 bits */
#define QDMA_RXMSG_SPTAG_SHIFT    14
#define QDMA_RXMSG_SPTAG_MASK     0xff

#define QDMA_RX_RING_0            0
#define QDMA_RX_RING_1            1
#define QDMA_MAX_TX_FRAME         65536

#define GDM1_MIB_BASE             0x0500
#define GDM4_MIB_BASE             0x2500
#define GDM4_FPORT                9 /* FE_PSE_PORT_GDM4 */
#define GDM4_SRCPORT              0x18 /* HSGMII_LAN_7581_ETH_SRCPORT */

/* GDM MIB counter offsets relative to GDM_BASE(_n). */
#define GDM_MIB_TX_OK_PKT_L       0x0104
#define GDM_MIB_TX_OK_PKT_H       0x0280
#define GDM_MIB_TX_OK_BYTE_L      0x010c
#define GDM_MIB_TX_OK_BYTE_H      0x0284
#define GDM_MIB_TX_ETH_BC         0x011c
#define GDM_MIB_TX_ETH_MC         0x0120
#define GDM_MIB_RX_OK_PKT_L       0x0148
#define GDM_MIB_RX_OK_PKT_H       0x0290
#define GDM_MIB_RX_OK_BYTE_L      0x015c
#define GDM_MIB_RX_OK_BYTE_H      0x0294
#define GDM_MIB_RX_ETH_BC         0x016c
#define GDM_MIB_RX_ETH_MC         0x0170

static void airoha_eth_mib_add64(AirohaEthState *s, uint32_t lo_off,
                                 uint32_t hi_off, uint64_t delta)
{
    uint64_t val = ((uint64_t)s->fe_regs[hi_off / 4] << 32) |
                   s->fe_regs[lo_off / 4];

    val += delta;
    s->fe_regs[lo_off / 4] = (uint32_t)val;
    s->fe_regs[hi_off / 4] = (uint32_t)(val >> 32);
}

static bool airoha_eth_is_broadcast(const uint8_t *buf)
{
    for (int i = 0; i < 6; i++) {
        if (buf[i] != 0xff) {
            return false;
        }
    }
    return true;
}

static void airoha_eth_mib_count(AirohaEthState *s, uint32_t base,
                                 bool tx, const uint8_t *buf, size_t len)
{
    uint32_t pkt_lo = base +
        (tx ? GDM_MIB_TX_OK_PKT_L : GDM_MIB_RX_OK_PKT_L);
    uint32_t pkt_hi = base +
        (tx ? GDM_MIB_TX_OK_PKT_H : GDM_MIB_RX_OK_PKT_H);
    uint32_t byte_lo = base +
        (tx ? GDM_MIB_TX_OK_BYTE_L : GDM_MIB_RX_OK_BYTE_L);
    uint32_t byte_hi = base +
        (tx ? GDM_MIB_TX_OK_BYTE_H : GDM_MIB_RX_OK_BYTE_H);

    airoha_eth_mib_add64(s, pkt_lo, pkt_hi, 1);
    airoha_eth_mib_add64(s, byte_lo, byte_hi, len);

    if (len < 6) {
        return;
    }
    if (airoha_eth_is_broadcast(buf)) {
        uint32_t off = base +
            (tx ? GDM_MIB_TX_ETH_BC : GDM_MIB_RX_ETH_BC);
        s->fe_regs[off / 4]++;
    } else if (buf[0] & 1) {
        uint32_t off = base +
            (tx ? GDM_MIB_TX_ETH_MC : GDM_MIB_RX_ETH_MC);
        s->fe_regs[off / 4]++;
    }
}

static inline uint32_t qdma_status_off(int idx)
{
    switch (idx) {
    case 0: return 0x0020;
    case 1: return 0x0024;
    case 2: return 0x0720;
    case 3: return 0x0724;
    default: return 0x0730;
    }
}

static inline uint32_t qdma_enable_off(int bank, int idx)
{
    switch (idx) {
    case 0: return 0x0028 + (bank << 3);
    case 1: return 0x002c + (bank << 3);
    case 2: return 0x0740 + (bank << 5);
    case 3: return 0x0744 + (bank << 5);
    default: return 0x0750 + (bank << 5);
    }
}

static inline uint32_t qdma_tx_ring_base_off(int qid)
{
    return qid < 8 ? 0x0100 + (qid << 5) : 0x0b00 + ((qid - 8) << 5);
}

static inline uint32_t qdma_tx_ring_cpu_off(int qid)
{
    return qdma_tx_ring_base_off(qid) + 0x08;
}

static inline uint32_t qdma_tx_ring_dma_off(int qid)
{
    return qdma_tx_ring_base_off(qid) + 0x0c;
}

static inline uint32_t qdma_rx_ring_base_off(int qid)
{
    return qid < 16 ? 0x0200 + (qid << 5) : 0x0e00 + ((qid - 16) << 5);
}

static inline uint32_t qdma_rx_ring_size_off(int qid)
{
    return qdma_rx_ring_base_off(qid) + 0x04;
}

static inline uint32_t qdma_rx_ring_cpu_off(int qid)
{
    return qdma_rx_ring_base_off(qid) + 0x08;
}

static inline uint32_t qdma_rx_ring_dma_off(int qid)
{
    return qdma_rx_ring_base_off(qid) + 0x0c;
}

static inline uint32_t qdma_tx_irq_base_off(int id)
{
    return id ? 0x0048 : 0x0050;
}

static inline uint32_t qdma_tx_irq_cfg_off(int id)
{
    return id ? 0x004c : 0x0054;
}

static inline uint32_t qdma_tx_irq_clear_off(int id)
{
    return id ? 0x0064 : 0x0058;
}

static inline uint32_t qdma_tx_irq_status_off(int id)
{
    return id ? 0x0068 : 0x005c;
}

/* TRTCM parameter registers use an indirect request/data window. */
static bool airoha_qdma_trtcm_lookup(hwaddr addr, unsigned *block,
                                     hwaddr *reg)
{
    static const hwaddr bases[AIROHA_ETH_NUM_TRTCM_BLOCKS] = {
        0x0070, /* REG_INGRESS_TRTCM_CFG */
        0x1010, /* REG_EGRESS_TRTCM_CFG */
        0x1080, /* REG_GLB_TRTCM_CFG */
        0x1150, /* REG_SLA_TRTCM_CFG */
    };

    for (unsigned i = 0; i < ARRAY_SIZE(bases); i++) {
        if (addr >= bases[i] && addr < bases[i] + QDMA_TRTCM_BLOCK_SIZE) {
            *block = i;
            *reg = addr - bases[i];
            return true;
        }
    }
    return false;
}

static AirohaQdmaTrtcmParam *airoha_qdma_trtcm_find_param(
    AirohaQdmaTrtcmBlock *t, uint32_t key, bool create)
{
    AirohaQdmaTrtcmParam *free_slot = NULL;

    for (unsigned i = 0; i < AIROHA_ETH_NUM_TRTCM_PARAMS; i++) {
        AirohaQdmaTrtcmParam *p = &t->params[i];

        if (p->valid) {
            if (p->key == key) {
                return p;
            }
        } else if (!free_slot) {
            free_slot = p;
        }
    }
    if (!create || !free_slot) {
        return NULL;
    }
    free_slot->valid = 1;
    free_slot->key = key;
    free_slot->lo = 0;
    free_slot->hi = 0;
    return free_slot;
}

/* ------------------------------------------------------------------ */
/* DMA helpers                                                         */

static MemTxResult eth_dma_read(dma_addr_t addr, void *buf, size_t len)
{
    return dma_memory_read(&address_space_memory, addr, buf, len,
                           MEMTXATTRS_UNSPECIFIED);
}

static MemTxResult eth_dma_write(dma_addr_t addr, const void *buf, size_t len)
{
    return dma_memory_write(&address_space_memory, addr, buf, len,
                            MEMTXATTRS_UNSPECIFIED);
}

/* ------------------------------------------------------------------ */
/* Checksum and TSO offload                                            */

static uint16_t eth_csum_fold32(uint32_t sum)
{
    while (sum >> 16) {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    return ~sum & 0xffff;
}

static uint32_t eth_csum_add(uint32_t sum, const uint8_t *p, size_t len)
{
    return net_checksum_add_cont(len, (uint8_t *)p, 0) + sum;
}

static bool eth_parse_l3l4(uint8_t *f, size_t len, size_t *l3, int *ipver,
                           size_t *l4, int *proto)
{
    size_t off = 12;
    uint16_t et;

    if (len < 14) {
        return false;
    }
    et = lduw_be_p(f + off);
    while ((et == 0x8100 || et == 0x88a8) && off + 6 <= len) {
        off += 4;
        et = lduw_be_p(f + off);
    }
    off += 2;
    *l3 = off;
    if (et == 0x0800 && len >= off + 20) {
        *ipver = 4;
        *l4 = off + (f[off] & 0xf) * 4;
        *proto = f[off + 9];
    } else if (et == 0x86dd && len >= off + 40) {
        *ipver = 6;
        *l4 = off + 40;
        *proto = f[off + 6];
    } else {
        return false;
    }
    return (*proto == 6 || *proto == 17) && *l4 + 8 <= len;
}

static void eth_fix_checksums(uint8_t *f, size_t len)
{
    size_t l3, l4, l4len;
    int ipver, proto;
    uint32_t sum = 0;
    uint16_t c;
    int coff;

    if (!eth_parse_l3l4(f, len, &l3, &ipver, &l4, &proto)) {
        return;
    }
    if (ipver == 4) {
        size_t tot = lduw_be_p(f + l3 + 2);
        if (l3 + tot <= len) {
            len = l3 + tot;
        }
        stw_be_p(f + l3 + 10, 0);
        stw_be_p(f + l3 + 10,
                 eth_csum_fold32(eth_csum_add(0, f + l3, l4 - l3)));
        sum = eth_csum_add(sum, f + l3 + 12, 8);
    } else {
        size_t pl = lduw_be_p(f + l3 + 4);
        if (l3 + 40 + pl <= len) {
            len = l3 + 40 + pl;
        }
        sum = eth_csum_add(sum, f + l3 + 8, 32);
    }
    l4len = len - l4;
    sum += proto + l4len;
    coff = proto == 6 ? 16 : 6;
    if (l4 + coff + 2 > len) {
        return;
    }
    stw_be_p(f + l4 + coff, 0);
    sum = eth_csum_add(sum, f + l4, l4len);
    c = eth_csum_fold32(sum);
    if (proto == 17 && c == 0) {
        c = 0xffff;
    }
    stw_be_p(f + l4 + coff, c);
}

static void airoha_eth_wan_tx(AirohaEthState *s, const uint8_t *buf,
                              size_t len)
{
    NetClientState *nc;

    if (!s->nic) {
        return;
    }
    nc = qemu_get_queue(s->nic);
    if (!nc->peer || nc->link_down) {
        return;
    }
    qemu_send_packet(nc, buf, len);
}

void airoha_eth_ppe_transmit(AirohaEthState *s, unsigned port,
                             const uint8_t *buf, size_t len, uint16_t tag)
{
    if (port == 9) {
        airoha_eth_mib_count(s, GDM4_MIB_BASE, true, buf, len);
        airoha_eth_wan_tx(s, buf, len);
    } else if (port == 1 && s->gsw) {
        airoha_eth_mib_count(s, GDM1_MIB_BASE, true, buf, len);
        airoha_gsw_tx_from_cpu(s->gsw, buf, len, tag);
    }
}

static void eth_tx_sink(AirohaEthState *s, int qdma_id, uint32_t msg1,
                        uint8_t *f, size_t len, uint16_t tag)
{
    uint8_t fport = (msg1 >> QDMA_TXMSG_FPORT_SHIFT) &
                    QDMA_TXMSG_FPORT_MASK;

    if (qdma_id == 1 && fport == GDM4_FPORT) {
        airoha_eth_mib_count(s, GDM4_MIB_BASE, true, f, len);
        airoha_eth_wan_tx(s, f, len);
        return;
    }
    if (s->gsw) {
        airoha_eth_mib_count(s, GDM1_MIB_BASE, true, f, len);
        airoha_gsw_tx_from_cpu(s->gsw, f, len, tag);
    }
}

static void eth_tso_segment(AirohaEthState *s, int qdma_id, uint32_t msg1,
                            uint8_t *f, size_t len, uint16_t tag)
{
    size_t l3, l4, hlen, payload, off;
    int ipver, proto;
    uint16_t mss, ipid;
    uint32_t seq;
    uint8_t flags;
    g_autofree uint8_t *seg = NULL;

    if (!eth_parse_l3l4(f, len, &l3, &ipver, &l4, &proto) || proto != 6) {
        eth_fix_checksums(f, len);
        eth_tx_sink(s, qdma_id, msg1, f, len, tag);
        return;
    }
    hlen = l4 + ((f[l4 + 12] >> 4) * 4);
    mss = lduw_be_p(f + l4 + 16);
    if (hlen >= len || mss == 0) {
        eth_fix_checksums(f, len);
        eth_tx_sink(s, qdma_id, msg1, f, len, tag);
        return;
    }
    payload = len - hlen;
    seq = ldl_be_p(f + l4 + 4);
    flags = f[l4 + 13];
    ipid = ipver == 4 ? lduw_be_p(f + l3 + 4) : 0;
    seg = g_malloc(hlen + mss);

    for (off = 0; off < payload; off += mss) {
        size_t n = MIN(mss, payload - off);
        bool last = off + n >= payload;

        memcpy(seg, f, hlen);
        memcpy(seg + hlen, f + hlen + off, n);
        if (ipver == 4) {
            stw_be_p(seg + l3 + 2, hlen - l3 + n);
            stw_be_p(seg + l3 + 4, ipid++);
        } else {
            stw_be_p(seg + l3 + 4, hlen - l3 - 40 + n);
        }
        stl_be_p(seg + l4 + 4, seq + off);
        seg[l4 + 13] = flags;
        if (!last) {
            seg[l4 + 13] &= ~(0x01 | 0x08);
        }
        if (off) {
            seg[l4 + 13] &= ~0x80;
        }
        eth_fix_checksums(seg, hlen + n);
        eth_tx_sink(s, qdma_id, msg1, seg, hlen + n, tag);
    }
}

/* ------------------------------------------------------------------ */
/* QDMA                                                                */

static void airoha_qdma_update_irq(AirohaQdmaState *q)
{
    int b, i;

    for (b = 0; b < 4; b++) {
        bool active = false;
        int irq_index = q->id * 4 + b;

        for (i = 0; i < 5; i++) {
            uint32_t sts = q->regs[qdma_status_off(i) / 4];
            uint32_t en = q->regs[qdma_enable_off(b, i) / 4];
            if (sts & en) {
                active = true;
                break;
            }
        }
        if (irq_index < AIROHA_ETH_NUM_IRQS && q->eth->irqs[irq_index]) {
            qemu_set_irq(q->eth->irqs[irq_index], active);
        }
    }
}

static void airoha_qdma_reset(AirohaQdmaState *q)
{
    int i;

    memset(q->regs, 0, sizeof(q->regs));
    memset(q->trtcm, 0, sizeof(q->trtcm));
    q->regs[0] = 0x106;
    q->regs[QDMA_REG_GLOBAL_CFG / 4] = 0x100800f0;
    for (i = 0; i < AIROHA_ETH_NUM_TX_IRQ_QUEUES; i++) {
        AirohaQdmaIrqQueue *iq = &q->tx_irq[i];

        iq->rd = iq->wr = iq->pending = 0;
        timer_del(iq->timer);
    }
    for (i = 0; i < AIROHA_ETH_NUM_TX_RINGS; i++) {
        g_clear_pointer(&q->tx_frame[i].data, g_free);
        memset(&q->tx_frame[i], 0, sizeof(q->tx_frame[i]));
    }
    airoha_qdma_update_irq(q);
}

static uint32_t qdma_irq_bit(int id)
{
    return BIT(id ? 4 : 0);
}

static bool qdma_irq_enabled(AirohaQdmaState *q, int id)
{
    return q->regs[QDMA_REG_GLOBAL_CFG / 4] & BIT(19 + id);
}

static void qdma_irq_timeout(void *opaque)
{
    AirohaQdmaIrqQueue *iq = opaque;
    AirohaQdmaState *q = iq->qdma;

    if (iq->pending && qdma_irq_enabled(q, iq->id)) {
        q->regs[qdma_status_off(0) / 4] |= qdma_irq_bit(iq->id);
        airoha_qdma_update_irq(q);
    }
}

static void qdma_irq_schedule(AirohaQdmaState *q, int id)
{
    AirohaQdmaIrqQueue *iq = &q->tx_irq[id];
    uint32_t threshold = (q->regs[qdma_tx_irq_cfg_off(id) / 4] >> 16) & 0xfff;
    uint32_t ptime = q->regs[(id ? 0x6c : 0x60) / 4] & 0xffff;

    if (!iq->pending || !qdma_irq_enabled(q, id)) {
        timer_del(iq->timer);
        return;
    }
    if (iq->pending > threshold) {
        q->regs[qdma_status_off(0) / 4] |= qdma_irq_bit(id);
    }
    if (ptime) {
        if (!timer_pending(iq->timer)) {
            timer_mod(iq->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      (int64_t)ptime * 20000);
        }
    } else {
        timer_del(iq->timer);
    }
}

static int qdma_tx_irq_id(AirohaQdmaState *q, int qid)
{
    return !!(q->regs[(qdma_tx_ring_base_off(qid) + 4) / 4] & BIT(4));
}

static bool qdma_tx_irq_has_room(AirohaQdmaState *q, int qid)
{
    int id = qdma_tx_irq_id(q, qid);
    uint32_t depth = q->regs[qdma_tx_irq_cfg_off(id) / 4] & 0xfff;

    if (!qdma_irq_enabled(q, id)) {
        return true;
    }
    if (!depth || !q->regs[qdma_tx_irq_base_off(id) / 4]) {
        return false;
    }
    if (q->tx_irq[id].pending >= depth) {
        q->regs[qdma_status_off(0) / 4] |= BIT(id ? 5 : 1);
        airoha_qdma_update_irq(q);
        return false;
    }
    return true;
}

static bool airoha_qdma_tx_complete(AirohaQdmaState *q, int qid,
                                    uint32_t index)
{
    int iq_id = qdma_tx_irq_id(q, qid);
    AirohaQdmaIrqQueue *iq = &q->tx_irq[iq_id];
    uint32_t base = q->regs[qdma_tx_irq_base_off(iq_id) / 4];
    uint32_t cfg = q->regs[qdma_tx_irq_cfg_off(iq_id) / 4];
    uint32_t depth = cfg & 0xfff;
    uint32_t entry;
    uint32_t tmp;

    if (!qdma_irq_enabled(q, iq_id)) {
        return true;
    }
    if (!base || !depth || iq->pending >= depth) {
        return false;
    }

    /*
     * Mark completion entries valid in the upper reserved field.  The Linux
     * driver decodes ring/descriptor from bits 20:0 and treats 0xff as an
     * empty-slot sentinel, so a raw ring0/index255 entry would otherwise be
     * mistaken for an unused slot and permanently stall TX completion.
     */
    entry = BIT(31) | ((uint32_t)(qid & 0x1f) << 16) |
            (index & 0xffff);
    stl_le_p(&tmp, entry);
    if (eth_dma_write((uint64_t)base + (iq->wr % depth) * 4,
                      &tmp, 4) != MEMTX_OK) {
        qemu_log_mask(LOG_GUEST_ERROR, "airoha-qdma: completion DMA failed\n");
        return false;
    }
    iq->wr = (iq->wr + 1) % depth;
    iq->pending++;
    qdma_irq_schedule(q, iq_id);
    return true;
}

static void airoha_qdma_process_tx_ring(AirohaQdmaState *q, int qid)
{
    uint32_t base = q->regs[qdma_tx_ring_base_off(qid) / 4];
    uint32_t cpu = q->regs[qdma_tx_ring_cpu_off(qid) / 4] & 0xffff;
    uint32_t dma = q->regs[qdma_tx_ring_dma_off(qid) / 4] & 0xffff;
    AirohaQdmaTxFrame *frame = &q->tx_frame[qid];
    uint32_t global = q->regs[QDMA_REG_GLOBAL_CFG / 4];
    int guard = 0;
    bool completed = false;

    if (!base || !(global & QDMA_GLOBAL_TX_EN) ||
        device_is_in_reset(DEVICE(q->eth))) {
        return;
    }
    dma %= AIROHA_ETH_TX_DESC_NUM;
    cpu %= AIROHA_ETH_TX_DESC_NUM;

    while (dma != cpu && guard++ < AIROHA_ETH_TX_DESC_NUM) {
        uint32_t index = dma;
        uint64_t desc_addr = (uint64_t)base + (uint64_t)index * QDMA_DESC_SIZE;
        uint32_t dwords[QDMA_DESC_WORDS];
        uint32_t ctrl, addr, msg0, msg1, len;
        uint32_t old_ctrl;
        size_t old_len = frame->len;
        bool old_active = frame->active;
        bool old_drop = frame->drop;
        bool more;

        if (!qdma_tx_irq_has_room(q, qid) ||
            eth_dma_read(desc_addr, dwords, sizeof(dwords)) != MEMTX_OK) {
            break;
        }
        ctrl = ldl_le_p(&dwords[1]);
        old_ctrl = ctrl;
        if ((global & QDMA_GLOBAL_CHECK_DONE) && (ctrl & QDMA_DESC_DONE)) {
            break;
        }
        addr = ldl_le_p(&dwords[2]);
        msg0 = ldl_le_p(&dwords[4]);
        msg1 = ldl_le_p(&dwords[5]);
        len = ctrl & QDMA_DESC_LEN_MASK;
        more = !!(ctrl & QDMA_DESC_MORE);

        if (!frame->active) {
            if (!frame->data) {
                frame->data = g_malloc(QDMA_MAX_TX_FRAME);
            }
            frame->len = 0;
            frame->msg0 = msg0;
            frame->msg1 = msg1;
            frame->active = true;
            frame->drop = false;
        }

        if (len && !frame->drop) {
            if (frame->len + len > QDMA_MAX_TX_FRAME) {
                frame->drop = true;
            } else if (eth_dma_read(addr, frame->data + frame->len,
                                    len) != MEMTX_OK) {
                frame->drop = true;
            } else {
                frame->len += len;
            }
        }

        /* Mark descriptor done and push a completion entry */
        if (global & QDMA_GLOBAL_TX_WB_DONE) {
            ctrl |= QDMA_DESC_DONE;
            stl_le_p(&dwords[1], ctrl);
            if (eth_dma_write(desc_addr + 4, &dwords[1], 4) != MEMTX_OK) {
                goto rollback_frame;
            }
        }
        if (!airoha_qdma_tx_complete(q, qid, index)) {
            /* Leave ownership with the guest until completion is visible. */
            stl_le_p(&dwords[1], old_ctrl);
            if (global & QDMA_GLOBAL_TX_WB_DONE) {
                eth_dma_write(desc_addr + 4, &dwords[1], 4);
            }
            goto rollback_frame;
        }
        completed = true;

        dma = (index + 1) % AIROHA_ETH_TX_DESC_NUM;
        if (!more) {
            frame->active = false;
            if (!frame->drop && frame->len >= 14) {
                uint16_t tag = (frame->msg0 >> QDMA_TXMSG_SP_TAG_SHIFT) &
                               QDMA_TXMSG_SP_TAG_MASK;
                bool tso = !!(frame->msg0 & QDMA_TXMSG_TSO);
                bool csum = !!(frame->msg0 & (QDMA_TXMSG_ICO |
                                             QDMA_TXMSG_UCO |
                                             QDMA_TXMSG_TCO));
                if (tso) {
                    eth_tso_segment(q->eth, q->id, frame->msg1,
                                    frame->data, frame->len, tag);
                } else {
                    if (csum) {
                        eth_fix_checksums(frame->data, frame->len);
                    }
                    eth_tx_sink(q->eth, q->id, frame->msg1,
                                frame->data, frame->len, tag);
                }
            }
        }
        continue;

rollback_frame:
        frame->len = old_len;
        frame->active = old_active;
        frame->drop = old_drop;
        break;
    }

    q->regs[qdma_tx_ring_dma_off(qid) / 4] =
        (q->regs[qdma_tx_ring_dma_off(qid) / 4] & ~0xffff) | dma;

    if (completed) {
        airoha_qdma_update_irq(q);
    }
}

static void qdma_resume_tx(AirohaQdmaState *q)
{
    for (int i = 0; i < AIROHA_ETH_NUM_TX_RINGS; i++) {
        airoha_qdma_process_tx_ring(q, i);
    }
}

static uint64_t airoha_qdma_read(void *opaque, hwaddr addr, unsigned size)
{
    AirohaQdmaState *q = opaque;

    if (size != 4 || (addr & 3) || addr + 4 > QDMA_MMIO_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-qdma%d: bad read @0x%" HWADDR_PRIx
                      " size %u\n", q->id, addr, size);
        return 0;
    }

    if (addr == qdma_tx_irq_status_off(0) ||
        addr == qdma_tx_irq_status_off(1)) {
        int id = (addr == qdma_tx_irq_status_off(1));
        AirohaQdmaIrqQueue *iq = &q->tx_irq[id];
        uint32_t cfg = q->regs[qdma_tx_irq_cfg_off(id) / 4];
        uint32_t depth = cfg & 0xfff;
        uint32_t rd = depth ? (iq->rd % depth) : iq->rd;

        return ((iq->pending & 0xfff) << 16) | (rd & 0xfff);
    }

    if (addr == QDMA_REG_GLOBAL_CFG) {
        return q->regs[addr / 4] &
               ~(QDMA_GLOBAL_TX_BUSY | QDMA_GLOBAL_RX_BUSY);
    }

    if (addr == qdma_tx_irq_cfg_off(0) || addr == qdma_tx_irq_cfg_off(1) ||
        addr == qdma_tx_irq_base_off(0) || addr == qdma_tx_irq_base_off(1)) {
        return q->regs[addr / 4];
    }

    {
        unsigned block;
        hwaddr reg;

        if (airoha_qdma_trtcm_lookup(addr, &block, &reg) &&
            reg == QDMA_TRTCM_PARAM_CFG_OFF) {
            return q->regs[addr / 4] | QDMA_TRTCM_RW_DONE;
        }
    }

    return q->regs[addr / 4];
}

static void airoha_qdma_tx_irq_clear(AirohaQdmaState *q, int id,
                                     uint32_t value)
{
    AirohaQdmaIrqQueue *iq = &q->tx_irq[id];
    uint32_t cfg = q->regs[qdma_tx_irq_cfg_off(id) / 4];
    uint32_t depth = cfg & 0xfff;
    uint32_t clear = value & 0xff;

    if (!depth) {
        depth = 2048;
    }
    if (clear > iq->pending) {
        clear = iq->pending;
    }
    iq->rd = (iq->rd + clear) % depth;
    iq->pending -= clear;
    qdma_irq_schedule(q, id);
    qdma_resume_tx(q);
    airoha_qdma_update_irq(q);
}

static void airoha_qdma_write(void *opaque, hwaddr addr,
                              uint64_t value, unsigned size)
{
    AirohaQdmaState *q = opaque;
    uint32_t v = value;

    if (device_is_in_reset(DEVICE(q->eth))) {
        return;
    }

    if (size != 4 || (addr & 3) || addr + 4 > QDMA_MMIO_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-qdma%d: bad write @0x%" HWADDR_PRIx
                      " size %u val 0x%" PRIx64 "\n",
                      q->id, addr, size, value);
        return;
    }

    if (addr == qdma_status_off(0) || addr == qdma_status_off(1) ||
        addr == qdma_status_off(2) || addr == qdma_status_off(3) ||
        addr == qdma_status_off(4)) {
        q->regs[addr / 4] &= ~v;
        airoha_qdma_update_irq(q);
        return;
    }

    if (addr == qdma_tx_irq_clear_off(0) ||
        addr == qdma_tx_irq_clear_off(1)) {
        int id = (addr == qdma_tx_irq_clear_off(1));
        airoha_qdma_tx_irq_clear(q, id, v);
        return;
    }

    if (addr == QDMA_REG_GLOBAL_CFG) {
        if (v & QDMA_GLOBAL_RESET) {
            airoha_qdma_reset(q);
            v &= ~QDMA_GLOBAL_RESET;
            v |= QDMA_GLOBAL_RESET_DONE;
        }
        q->regs[addr / 4] = v;
        for (int i = 0; i < AIROHA_ETH_NUM_TX_IRQ_QUEUES; i++) {
            qdma_irq_schedule(q, i);
        }
        qdma_resume_tx(q);
        airoha_qdma_update_irq(q);
        return;
    }
    if (addr == 0) { /* QDMA_VERSION is RO */
        return;
    }
    if (addr == 0x60 || addr == 0x6c || addr == 0x54 || addr == 0x4c) {
        q->regs[addr / 4] = v;
        qdma_irq_schedule(q, addr == 0x6c || addr == 0x4c);
        qdma_resume_tx(q);
        airoha_qdma_update_irq(q);
        return;
    }

    if (addr == QDMA_REG_LMGR_INIT_CFG) {
        /* LMGR_INIT_START is self clearing */
        q->regs[addr / 4] = v & ~BIT(31);
        return;
    }

    {
        unsigned block;
        hwaddr reg;

        if (airoha_qdma_trtcm_lookup(addr, &block, &reg)) {
            AirohaQdmaTrtcmBlock *t = &q->trtcm[block];

            switch (reg) {
            case QDMA_TRTCM_DATA_LO_OFF:
                t->data_lo = v;
                q->regs[addr / 4] = v;
                return;
            case QDMA_TRTCM_DATA_HI_OFF:
                t->data_hi = v;
                q->regs[addr / 4] = v;
                return;
            case QDMA_TRTCM_PARAM_CFG_OFF: {
                uint32_t key = v & ~(QDMA_TRTCM_RW_CMD | QDMA_TRTCM_RW_DONE);

                if (v & QDMA_TRTCM_RW_CMD) {
                    AirohaQdmaTrtcmParam *p =
                        airoha_qdma_trtcm_find_param(t, key, true);

                    if (p) {
                        p->lo = t->data_lo;
                        p->hi = t->data_hi;
                    }
                } else {
                    AirohaQdmaTrtcmParam *p =
                        airoha_qdma_trtcm_find_param(t, key, false);

                    t->data_lo = p ? p->lo : 0;
                    t->data_hi = p ? p->hi : 0;
                    q->regs[(addr + 4) / 4] = t->data_lo;
                    q->regs[(addr + 8) / 4] = t->data_hi;
                }
                q->regs[addr / 4] = v | QDMA_TRTCM_RW_DONE;
                return;
            }
            default:
                break;
            }
        }
    }

    if (addr >= 0x0100 && addr < 0x0200) {
        int qid = (addr - 0x0100) >> 5;
        uint32_t reg = (addr - 0x0100) & 0x1f;
        if (qid < AIROHA_ETH_NUM_TX_RINGS) {
            if (reg == 0x08) { /* TX_CPU_IDX */
                q->regs[addr / 4] = v;
                airoha_qdma_process_tx_ring(q, qid);
                return;
            }
        }
    } else if (addr >= 0x0b00 && addr < 0x0e00) {
        int qid = 8 + ((addr - 0x0b00) >> 5);
        uint32_t reg = (addr - 0x0b00) & 0x1f;
        if (qid < AIROHA_ETH_NUM_TX_RINGS) {
            if (reg == 0x08) { /* TX_CPU_IDX */
                q->regs[addr / 4] = v;
                airoha_qdma_process_tx_ring(q, qid);
                return;
            }
        }
    }

    q->regs[addr / 4] = v;

    /* Enable-mask writes can change the IRQ output level. */
    if (addr == qdma_enable_off(0, 0) || addr == qdma_enable_off(1, 0) ||
        addr == qdma_enable_off(2, 0) || addr == qdma_enable_off(3, 0) ||
        addr == qdma_enable_off(0, 1) || addr == qdma_enable_off(1, 1) ||
        addr == qdma_enable_off(2, 1) || addr == qdma_enable_off(3, 1) ||
        addr == qdma_enable_off(0, 2) || addr == qdma_enable_off(1, 2) ||
        addr == qdma_enable_off(2, 2) || addr == qdma_enable_off(3, 2) ||
        addr == qdma_enable_off(0, 3) || addr == qdma_enable_off(1, 3) ||
        addr == qdma_enable_off(2, 3) || addr == qdma_enable_off(3, 3) ||
        addr == qdma_enable_off(0, 4) || addr == qdma_enable_off(1, 4) ||
        addr == qdma_enable_off(2, 4) || addr == qdma_enable_off(3, 4)) {
        airoha_qdma_update_irq(q);
    }
}

static const MemoryRegionOps airoha_qdma_ops = {
    .read = airoha_qdma_read,
    .write = airoha_qdma_write,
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
/* RX delivery from switch (GDM1) and WAN PHY (GDM4)                   */

static void airoha_eth_rx_deliver(AirohaEthState *s, int qdma_id, int qid,
                                  uint32_t sport, bool dsa,
                                  const uint8_t *buf, size_t len,
                                  const AirohaPpeCpu *ppe_cpu)
{
    AirohaQdmaState *q;
    uint32_t base, ndesc, cpu, dma, idx;
    uint64_t desc_addr;
    uint32_t dwords[QDMA_DESC_WORDS];
    uint32_t ctrl, cap, new_ctrl, msg0, msg1;
    uint64_t buf_addr;

    if (!s || !len || len > 0xffff) {
        return;
    }
    if (dsa && !s->gsw) {
        return;
    }
    q = &s->qdma[qdma_id];
    if (device_is_in_reset(DEVICE(s)) ||
        !(q->regs[QDMA_REG_GLOBAL_CFG / 4] & QDMA_GLOBAL_RX_EN)) {
        return;
    }

    base = q->regs[qdma_rx_ring_base_off(qid) / 4];
    ndesc = q->regs[qdma_rx_ring_size_off(qid) / 4] & 0xffff;
    cpu = q->regs[qdma_rx_ring_cpu_off(qid) / 4] & 0xffff;
    dma = q->regs[qdma_rx_ring_dma_off(qid) / 4] & 0xffff;
    if (!base || ndesc < 2) {
        return;
    }
    cpu %= ndesc;
    dma %= ndesc;
    if (cpu == dma) {
        return;
    }

    idx = dma;
    desc_addr = (uint64_t)base + (uint64_t)idx * QDMA_DESC_SIZE;
    if (eth_dma_read(desc_addr, dwords, sizeof(dwords)) != MEMTX_OK) {
        return;
    }
    ctrl = ldl_le_p(&dwords[1]);
    if ((q->regs[QDMA_REG_GLOBAL_CFG / 4] & QDMA_GLOBAL_CHECK_DONE) &&
        (ctrl & QDMA_DESC_DONE)) {
        return;
    }
    buf_addr = (uint32_t)ldl_le_p(&dwords[2]);
    if (q->regs[QDMA_REG_GLOBAL_CFG / 4] & QDMA_GLOBAL_RX_2B_OFFSET) {
        buf_addr += 2;
    }
    cap = ctrl & QDMA_DESC_LEN_MASK;
    if (len > cap) {
        return;
    }
    if (eth_dma_write(buf_addr, buf, len) != MEMTX_OK) {
        return;
    }

    new_ctrl = QDMA_DESC_DONE | (uint32_t)len;
    stl_le_p(&dwords[1], new_ctrl);
    if (dsa) {
        /*
         * SPTAG = 0xff forces the stack through the MTK DSA tag driver;
         * SPORT 0x10..0x14 maps to GDM1 port index 0.
         */
        msg0 = 0xffu << QDMA_RXMSG_SPTAG_SHIFT;
        msg1 = (sport << 21) | (0x08u << 16) | 0xffffu;
    } else {
        msg0 = 0;
        msg1 = (sport << 21) | 0xffffu;
    }
    if (ppe_cpu->valid) {
        msg1 = (sport << 21) | ((uint32_t)ppe_cpu->reason << 16) |
               ppe_cpu->index;
    }
    stl_le_p(&dwords[4], msg0);
    stl_le_p(&dwords[5], msg1);
    stl_le_p(&dwords[6], 0);
    stl_le_p(&dwords[7], 0);

    if (eth_dma_write(desc_addr, dwords, sizeof(dwords)) != MEMTX_OK) {
        return;
    }

    airoha_eth_mib_count(s, dsa ? GDM1_MIB_BASE : GDM4_MIB_BASE,
                         false, buf, len);

    dma = (idx + 1) % ndesc;
    q->regs[qdma_rx_ring_dma_off(qid) / 4] =
        (q->regs[qdma_rx_ring_dma_off(qid) / 4] & ~0xffff) | dma;

    /* qid 1 done bit is bit 1 of status register 1 */
    q->regs[qdma_status_off(1) / 4] |= BIT(qid);
    airoha_qdma_update_irq(q);
}

static void airoha_eth_ingress(AirohaEthState *s, bool dsa,
                               const uint8_t *buf, size_t len)
{
    AirohaPpeCpu cpu = { 0 };
    uint32_t fwd;
    unsigned dest;

    if (device_is_in_reset(DEVICE(s)) || len < 14) {
        return;
    }
    fwd = s->fe_regs[(dsa ? 0x500 : 0x2500) / 4];
    dest = (fwd >> ((buf[0] & 1) ? 4 : 12)) & 15;
    if (dest == 4 || dest == 8) {
        g_autofree uint8_t *frame = NULL;
        const uint8_t *input = buf;
        size_t input_len = len;

        /* The switch inserts its RX special tag before the EtherType. */
        if (dsa && len >= 18 && buf[12] == 0 && buf[13] < 7 &&
            buf[14] == 0 && buf[15] == 0) {
            frame = g_malloc(len - 4);
            memcpy(frame, buf, 12);
            memcpy(frame + 12, buf + 16, len - 16);
            input = frame;
            input_len -= 4;
        }
        if (airoha_ppe_receive(s, dest == 8, input, input_len, &cpu)) {
            airoha_eth_mib_count(s, dsa ? GDM1_MIB_BASE : GDM4_MIB_BASE,
                                 false, input, input_len);
            return;
        }
    }
    airoha_eth_rx_deliver(s, dsa ? 0 : 1,
                          dsa ? QDMA_RX_RING_1 : QDMA_RX_RING_0,
                          dsa ? 0x10 : GDM4_SRCPORT, dsa, buf, len, &cpu);
}

void airoha_eth_receive_frame(AirohaEthState *s, const uint8_t *buf,
                              size_t len)
{
    airoha_eth_ingress(s, true, buf, len);
}

bool airoha_eth_wan_link_up(AirohaEthState *s)
{
    NetClientState *nc;

    if (!s || !s->nic) {
        return false;
    }
    nc = qemu_get_queue(s->nic);
    return nc && nc->peer && !nc->link_down;
}

static ssize_t airoha_eth_wan_receive(NetClientState *nc,
                                      const uint8_t *buf, size_t size)
{
    AirohaEthState *s = qemu_get_nic_opaque(nc);

    if (s && size >= 14) {
        airoha_eth_ingress(s, false, buf, size);
    }
    return size;
}

static NetClientInfo net_airoha_eth_wan_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .receive = airoha_eth_wan_receive,
};

/* ------------------------------------------------------------------ */
/* FE register file                                                    */

static void airoha_fe_reset(AirohaEthState *s)
{
    memset(s->fe_regs, 0, sizeof(s->fe_regs));
    airoha_ppe_reset(s);
}

static uint64_t airoha_fe_read(void *opaque, hwaddr addr, unsigned size)
{
    AirohaEthState *s = opaque;
    uint32_t v;

    if (size != 4 || (addr & 3) || addr + 4 > FE_MMIO_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-eth: bad FE read @0x%" HWADDR_PRIx
                      " size %u\n", addr, size);
        return 0;
    }
    if (airoha_ppe_read(s, addr, &v)) {
        return v;
    }
    return s->fe_regs[addr / 4];
}

static void airoha_fe_write(void *opaque, hwaddr addr,
                            uint64_t value, unsigned size)
{
    AirohaEthState *s = opaque;
    uint32_t v = value;

    if (size != 4 || (addr & 3) || addr + 4 > FE_MMIO_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-eth: bad FE write @0x%" HWADDR_PRIx
                      " size %u val 0x%" PRIx64 "\n",
                      addr, size, value);
        return;
    }

    if (addr == FE_REG_MC_VLAN_CFG) {
        /* command completes immediately */
        s->fe_regs[addr / 4] = v | BIT(31);
        return;
    }
    if (device_is_in_reset(DEVICE(s))) {
        return;
    }
    if (airoha_ppe_write(s, addr, v)) {
        return;
    }

    s->fe_regs[addr / 4] = v;
}

static const MemoryRegionOps airoha_fe_ops = {
    .read = airoha_fe_read,
    .write = airoha_fe_write,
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
/* Device                                                              */

static void airoha_eth_reset_state(AirohaEthState *s)
{
    int i;

    airoha_fe_reset(s);
    for (i = 0; i < AIROHA_ETH_NUM_QDMA; i++) {
        airoha_qdma_reset(&s->qdma[i]);
    }
}

static void airoha_eth_reset(DeviceState *dev)
{
    airoha_eth_reset_state(AIROHA_ETH(dev));
}

static void airoha_eth_init(Object *obj)
{
    AirohaEthState *s = AIROHA_ETH(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    int i;

    airoha_ppe_init(s);

    memory_region_init_io(&s->fe_iomem, obj, &airoha_fe_ops, s,
                          TYPE_AIROHA_ETH ".fe", FE_MMIO_SIZE);
    sysbus_init_mmio(sbd, &s->fe_iomem);

    for (i = 0; i < AIROHA_ETH_NUM_QDMA; i++) {
        AirohaQdmaState *q = &s->qdma[i];
        char name[32];

        q->eth = s;
        q->id = i;
        for (int j = 0; j < AIROHA_ETH_NUM_TX_IRQ_QUEUES; j++) {
            AirohaQdmaIrqQueue *iq = &q->tx_irq[j];

            iq->qdma = q;
            iq->id = j;
            iq->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, qdma_irq_timeout, iq);
        }
        snprintf(name, sizeof(name), TYPE_AIROHA_ETH ".qdma%d", i);
        memory_region_init_io(&q->iomem, obj, &airoha_qdma_ops, q,
                              name, QDMA_MMIO_SIZE);
        sysbus_init_mmio(sbd, &q->iomem);
    }

    for (i = 0; i < AIROHA_ETH_NUM_IRQS; i++) {
        sysbus_init_irq(sbd, &s->irqs[i]);
    }
}

static void airoha_eth_realize(DeviceState *dev, Error **errp)
{
    AirohaEthState *s = AIROHA_ETH(dev);

    airoha_eth_reset_state(s);
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    s->nic = qemu_new_nic(&net_airoha_eth_wan_info, &s->conf,
                          object_get_typename(OBJECT(dev)), dev->id,
                          &dev->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);
}

static void airoha_eth_unrealize(DeviceState *dev)
{
    AirohaEthState *s = AIROHA_ETH(dev);

    if (s->nic) {
        qemu_del_nic(s->nic);
        s->nic = NULL;
    }
}

static void airoha_eth_finalize(Object *obj)
{
    AirohaEthState *s = AIROHA_ETH(obj);

    g_free(s->ppe);

    for (int i = 0; i < AIROHA_ETH_NUM_QDMA; i++) {
        AirohaQdmaState *q = &s->qdma[i];

        for (int j = 0; j < AIROHA_ETH_NUM_TX_IRQ_QUEUES; j++) {
            timer_free(q->tx_irq[j].timer);
        }
        for (int j = 0; j < AIROHA_ETH_NUM_TX_RINGS; j++) {
            g_free(q->tx_frame[j].data);
        }
    }
}

static const Property airoha_eth_properties[] = {
    DEFINE_NIC_PROPERTIES(AirohaEthState, conf),
};

static void airoha_eth_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = airoha_eth_realize;
    dc->unrealize = airoha_eth_unrealize;
    device_class_set_props(dc, airoha_eth_properties);
    device_class_set_legacy_reset(dc, airoha_eth_reset);
    dc->desc = "Airoha AN7581 Ethernet frame engine";
}

static const TypeInfo airoha_eth_types[] = {
    {
        .name           = TYPE_AIROHA_ETH,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(AirohaEthState),
        .instance_init  = airoha_eth_init,
        .instance_finalize = airoha_eth_finalize,
        .class_init     = airoha_eth_class_init,
    },
};

DEFINE_TYPES(airoha_eth_types)
