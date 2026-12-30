/*
 * AN7581 PPE: 80-byte FOE ABI shared with the Linux airoha driver.
 * Functional model: table access and packet transformations are synchronous.
 * Register reference: AN7581 Programming Guide v0.2, PPE RAM/Update SRAM.
 * ABI reference: Linux drivers/net/ethernet/airoha/airoha_eth.h and
 * airoha_ppe.c. Hardware hash/collision timing and NPU firmware are omitted.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/net/airoha-eth.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "trace.h"

#define PPE_BASE(n) ((n) ? 0x1c00 : 0xc00)
#define PPE_REG(s, n, r) ((s)->fe_regs[(PPE_BASE(n) + (r)) / 4])
#define FOE_STATE(v) (((v) >> 28) & 3)
#define FOE_TYPE(v) (((v) >> 25) & 7)
#define FOE_STATIC BIT(31)
#define FOE_UDP BIT(30)
#define FOE_TTL BIT(24)

static uint32_t ppe_timestamp(AirohaEthState *s);

static uint32_t ppe_age(AirohaEthState *s, unsigned n, uint32_t ib1)
{
    uint32_t cfg = PPE_REG(s, n, 0x21c), now = ppe_timestamp(s);
    unsigned state = FOE_STATE(ib1), delta = 0, mask = 0x7fff;

    if (ib1 & FOE_STATIC) {
        return ib1;
    }
    if (state == 1 && (cfg & BIT(8))) {
        delta = PPE_REG(s, n, 0x238) & 0xff;
        mask = 0xff;
    } else if (state == 2) {
        if ((ib1 & FOE_UDP) && (cfg & BIT(10))) {
            delta = PPE_REG(s, n, 0x23c) & 0x7fff;
        } else if (!(ib1 & FOE_UDP) && (cfg & BIT(9))) {
            delta = PPE_REG(s, n, 0x240) & 0x7fff;
        }
    }
    if (delta && ((now - ib1) & mask) >= delta) {
        s->ppe[n].aged++;
        return 0;
    }
    return ib1;
}

static uint32_t ppe_timestamp(AirohaEthState *s)
{
    int64_t unit = (s->ppe_ts_base & BIT(16)) ? 100000000 : 1000000000;
    uint64_t elapsed = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->ppe_ts_epoch;

    return (s->ppe_ts_base & BIT(16)) |
           ((s->ppe_ts_base + elapsed / unit) & 0xffff);
}

static bool ppe_decode(hwaddr addr, unsigned *n, unsigned *reg)
{
    for (unsigned i = 0; i < 2; i++) {
        if (addr >= PPE_BASE(i) + 0x200 && addr < PPE_BASE(i) + 0x400) {
            *n = i;
            *reg = addr - PPE_BASE(i);
            return true;
        }
    }
    return false;
}

void airoha_ppe_reset(AirohaEthState *s)
{
    memset(s->ppe, 0, 2 * sizeof(*s->ppe));
    s->ppe_ts_base = 0;
    s->ppe_ts_epoch = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    for (unsigned n = 0; n < 2; n++) {
        /* Keep the engine disabled until software explicitly enables it. */
        PPE_REG(s, n, 0x200) = 0x0006030e;
        PPE_REG(s, n, 0x21c) = 0x3004;
        PPE_REG(s, n, 0x3f0) = 0xffffffff;
    }
}

static char *ppe_stats(Object *obj, Error **errp)
{
    AirohaEthState *s = AIROHA_ETH(obj);
    GString *str = g_string_new("{");

    for (unsigned n = 0; n < 2; n++) {
        AirohaPpeState *p = &s->ppe[n];

        g_string_append_printf(str,
            "%s\"ppe%u\":{\"hits\":%" PRIu64 ",\"bytes\":%" PRIu64
            ",\"learned\":%" PRIu64 ",\"cpu\":%" PRIu64
            ",\"dropped\":%" PRIu64 ",\"aged\":%" PRIu64
            ",\"dma_errors\":%" PRIu64 "}",
            n ? "," : "", n, p->hits, p->bytes, p->learned, p->cpu,
            p->dropped, p->aged, p->dma_errors);
    }
    g_string_append_c(str, '}');
    return g_string_free(str, false);
}

void airoha_ppe_init(AirohaEthState *s)
{
    s->ppe = g_new0(AirohaPpeState, 2);
    object_property_add_str(OBJECT(s), "ppe-stats", ppe_stats, NULL);
}

bool airoha_ppe_read(AirohaEthState *s, hwaddr addr, uint32_t *value)
{
    if (addr == 0x10) {
        *value = ppe_timestamp(s);
        return true;
    }
    return false;
}

bool airoha_ppe_write(AirohaEthState *s, hwaddr addr, uint32_t v)
{
    unsigned n, reg;
    AirohaPpeState *p;

    if (addr == 0x10) {
        s->ppe_ts_base = v & 0x1ffff;
        s->ppe_ts_epoch = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        return true;
    }
    if (!ppe_decode(addr, &n, &reg)) {
        return false;
    }
    p = &s->ppe[n];
    if (reg == 0x200) {
        PPE_REG(s, n, reg) = v & ~BIT(31); /* no asynchronous busy state */
    } else if (reg == 0x31c) {
        unsigned index = (v >> 8) & 0xffff;

        if (v & BIT(3)) {
            memset(p->sram, 0, sizeof(p->sram));
        }
        if (v & 1) {
            /* Linux addresses bank 1 as 8192..16383. Local aliases work too. */
            if (n && index >= 8192 && index < 16384) {
                index -= 8192;
            }
            if (index < AIROHA_PPE_SRAM_ENTRIES && !(v & 0xf0)) {
                if (v & 2) {
                    memcpy(p->sram[index], &PPE_REG(s, n, 0x320), 80);
                } else {
                    p->sram[index][0] = ppe_age(s, n, p->sram[index][0]);
                    memcpy(&PPE_REG(s, n, 0x320), p->sram[index], 80);
                }
            } else {
                memset(&PPE_REG(s, n, 0x320), 0, 80);
                qemu_log_mask(LOG_UNIMP,
                              "airoha-ppe%u: RAM index/offset 0x%x\n", n, v);
            }
        }
        /* ACK is write-clear, INIT self-clears; no dual-write success claim. */
        PPE_REG(s, n, reg) = (v & ~(BIT(31) | BIT(30) | BIT(3))) |
                             ((v & 1) ? BIT(31) : 0);
    } else if (reg == 0x370) {
        unsigned sel = (v >> 2) & 3;
        unsigned index = (v >> 8) & 15;
        unsigned offset = (v >> 4) & 15;

        if (v & 1) {
            if (v & 2) {
                p->update[sel][index][offset] = PPE_REG(s, n, 0x374);
            } else {
                PPE_REG(s, n, 0x374) = p->update[sel][index][offset];
            }
        }
        PPE_REG(s, n, reg) = (v & ~BIT(31)) | ((v & 1) ? BIT(31) : 0);
    } else {
        PPE_REG(s, n, reg) = v;
    }
    return true;
}

/* No hidden host flow cache: every lookup observes guest DRAM updates. */
static bool ppe_entry(AirohaEthState *s, unsigned n, unsigned index,
                       uint32_t *entry, bool write)
{
    uint32_t le[AIROHA_PPE_ENTRY_WORDS];
    uint64_t addr;
    MemTxResult result;

    if (index < AIROHA_PPE_SRAM_ENTRIES) {
        if (write) {
            memcpy(s->ppe[n].sram[index], entry, sizeof(le));
        } else {
            memcpy(entry, s->ppe[n].sram[index], sizeof(le));
        }
        return true;
    }
    addr = PPE_REG(s, n, 0x220);
    if (!addr) {
        return false;
    }
    addr += (uint64_t)(index - AIROHA_PPE_SRAM_ENTRIES) * sizeof(le);
    if (write) {
        for (unsigned i = 0; i < ARRAY_SIZE(le); i++) {
            le[i] = cpu_to_le32(entry[i]);
        }
        result = dma_memory_write(&address_space_memory, addr, le, sizeof(le),
                                   MEMTXATTRS_UNSPECIFIED);
    } else {
        result = dma_memory_read(&address_space_memory, addr, le, sizeof(le),
                                  MEMTXATTRS_UNSPECIFIED);
        if (result == MEMTX_OK) {
            for (unsigned i = 0; i < ARRAY_SIZE(le); i++) {
                entry[i] = le32_to_cpu(le[i]);
            }
        }
    }
    return result == MEMTX_OK;
}

static uint32_t ppe_sum(const uint8_t *p, size_t len, uint32_t sum)
{
    for (size_t i = 0; i < len; i++) {
        sum += (uint32_t)p[i] << ((i & 1) ? 0 : 8);
    }
    while (sum >> 16) {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    return sum;
}

static bool ppe_cpu(AirohaEthState *s, unsigned n, AirohaPpeCpu *cpu,
                     unsigned index, unsigned reason)
{
    cpu->valid = true;
    cpu->index = index;
    cpu->reason = reason;
    trace_airoha_ppe_cpu(n, index, reason);
    if (!(PPE_REG(s, n, 0x3f0) & BIT(reason))) {
        s->ppe[n].dropped++;
        return true;
    }
    s->ppe[n].cpu++;
    return false;
}

bool airoha_ppe_receive(AirohaEthState *s, unsigned n, const uint8_t *buf,
                        size_t len, AirohaPpeCpu *cpu)
{
    uint32_t entry[20], empty[20] = { 0 };
    uint32_t hashcfg = PPE_REG(s, n, 0x250);
    uint32_t cfg = PPE_REG(s, n, 0x21c);
    uint32_t global = PPE_REG(s, n, 0x200);
    unsigned first = UINT_MAX, found = UINT_MAX, entries, proto, iplen, l4len;
    unsigned csumoff, state, timestamp = ppe_timestamp(s);
    uint32_t src, dst, ports, pseudo;
    bool udp;

    if (!(global & 1)) {
        return false;
    }
    /* This stage supports plain unicast IPv4 NAPT only. */
    if (len < 34 || (buf[0] & 1) || lduw_be_p(buf + 12) != 0x0800 ||
        buf[14] != 0x45 || !(PPE_REG(s, n, 0x204) & BIT(13)) ||
        (cfg & BIT(3))) {
        return ppe_cpu(s, n, cpu, 0xffff, 0x16);
    }
    iplen = lduw_be_p(buf + 16);
    proto = buf[23];
    udp = proto == 17;
    if (iplen < (udp ? 28 : 40) || iplen > len - 14 ||
        (proto != 6 && proto != 17) || (lduw_be_p(buf + 20) & 0x3fff)) {
        return ppe_cpu(s, n, cpu, 0xffff, 0x16);
    }
    l4len = iplen - 20;
    if ((udp && lduw_be_p(buf + 38) != l4len) ||
        (!udp && ((buf[46] >> 4) < 5 || (buf[46] >> 4) * 4 > l4len))) {
        return ppe_cpu(s, n, cpu, 0xffff, 0x16);
    }
    csumoff = udp ? 40 : 50;
    pseudo = ppe_sum(buf + 26, 8, proto + l4len);
    if (ppe_sum(buf + 14, 20, 0) != 0xffff) {
        if (global & BIT(3)) {
            s->ppe[n].dropped++;
            return true;
        }
        return ppe_cpu(s, n, cpu, 0xffff, 0x16);
    }
    if ((!udp || lduw_be_p(buf + csumoff)) &&
        ppe_sum(buf + 34, l4len, pseudo) != 0xffff) {
        if (global & BIT(2)) {
            s->ppe[n].dropped++;
            return true;
        }
        return ppe_cpu(s, n, cpu, 0xffff, 0x16);
    }
    if (!buf[22] && (global & BIT(4))) {
        s->ppe[n].dropped++;
        return true;
    }
    if (buf[22] <= 1 || (!udp && (buf[47] & 7))) {
        /* TTL exhaustion, SYN, FIN and RST require the software stack. */
        return ppe_cpu(s, n, cpu, 0xffff, 0x16);
    }
    src = ldl_be_p(buf + 26);
    dst = ldl_be_p(buf + 30);
    ports = ldl_be_p(buf + 34);
    entries = AIROHA_PPE_SRAM_ENTRIES +
              (1024 << MIN(cfg & 7, 4));
    for (unsigned i = 0; i < entries; i++) {
        uint32_t aged;

        if (i < AIROHA_PPE_SRAM_ENTRIES) {
            if (!(hashcfg & 1) ||
                i >= (1024 << MIN((cfg >> 24) & 7, 3))) {
                continue;
            }
        } else if (!(hashcfg & BIT(16))) {
            break;
        }
        if (!ppe_entry(s, n, i, entry, false)) {
            s->ppe[n].dma_errors++;
            return ppe_cpu(s, n, cpu, 0xffff, 0x16);
        }
        aged = ppe_age(s, n, entry[0]);
        if (aged != entry[0]) {
            entry[0] = aged;
            if (!ppe_entry(s, n, i, entry, true)) {
                s->ppe[n].dma_errors++;
                return ppe_cpu(s, n, cpu, 0xffff, 0x16);
            }
        }
        state = FOE_STATE(entry[0]);
        if (!state && first == UINT_MAX) {
            first = i;
        }
        if (state && FOE_TYPE(entry[0]) == 0 &&
            !!(entry[0] & FOE_UDP) == udp &&
            entry[1] == src && entry[2] == dst && entry[3] == ports) {
            found = i;
            break;
        }
    }
    if (found == UINT_MAX) {
        if (first == UINT_MAX || ((cfg >> 4) & 3) != 3) {
            return ppe_cpu(s, n, cpu, 0xffff, 0xc);
        }
        memcpy(entry, empty, sizeof(entry));
        entry[0] = (1 << 28) | (udp ? FOE_UDP : 0) | (1 << 8) |
                   (timestamp & 0xff);
        entry[1] = src;
        entry[2] = dst;
        entry[3] = ports;
        found = first;
        s->ppe[n].learned++;
        trace_airoha_ppe_learn(n, found, src, dst, ports);
    } else if (FOE_STATE(entry[0]) == 1) {
        unsigned packets = MIN(((entry[0] >> 8) & 0xffff) + 1, 0xffff);

        entry[0] = (entry[0] & 0xff000000) | (packets << 8) |
                   (timestamp & 0xff);
    } else if (FOE_STATE(entry[0]) == 2) {
        unsigned port = (entry[4] >> 5) & 15;
        uint16_t tag = 0, etype = entry[11] >> 16;
        g_autofree uint8_t *frame = NULL;
        bool zero_udp = udp && !lduw_be_p(buf + 40);

        /* VLAN, PPPoE, multicast, WiFi and tunnel actions must not misroute. */
        if ((entry[0] & (BIT(22) | 0x00ff0000)) ||
            (entry[4] & BIT(11)) || (entry[10] & (BIT(6) | BIT(7))) ||
            (port != 1 && port != 9) ||
            (port == 1 && !s->gsw) ||
            (etype != 0x0800 &&
             !(port == 1 && (etype & ~0x1e) == 0x8000 &&
               (etype & 0x1e)))) {
            return ppe_cpu(s, n, cpu, 0xffff, 0x16);
        }
        /* Honor a programmed egress MTU; zero means not configured. */
        unsigned mtu_index = port == 9 ? 7 : 1;
        unsigned mtu = (PPE_REG(s, n, 0x304 + (mtu_index / 2) * 4) >>
                        ((mtu_index & 1) * 16)) & 0x3fff;
        if (mtu && iplen + 14 > mtu) {
            return ppe_cpu(s, n, cpu, 0xffff, 0x16);
        }
        frame = g_memdup2(buf, len);
        if (entry[4] & BIT(9)) {
            /* DSCP remarking leaves the ingress ECN bits intact. */
            frame[15] = ((entry[4] >> 24) & 0xfc) | (frame[15] & 3);
        }
        stl_be_p(frame, entry[12]);
        stw_be_p(frame + 4, entry[13] >> 16);
        stl_be_p(frame + 6, entry[14]);
        stw_be_p(frame + 10, entry[15] >> 16);
        stl_be_p(frame + 26, entry[5]);
        stl_be_p(frame + 30, entry[6]);
        stl_be_p(frame + 34, entry[7]);
        if (entry[0] & FOE_TTL) {
            frame[22]--;
        }
        stw_be_p(frame + 24, 0);
        stw_be_p(frame + 24, ~ppe_sum(frame + 14, 20, 0));
        if (!zero_udp) {
            uint16_t c;

            stw_be_p(frame + csumoff, 0);
            pseudo = ppe_sum(frame + 26, 8, proto + l4len);
            c = ~ppe_sum(frame + 34, l4len, pseudo);
            stw_be_p(frame + csumoff, c ? c : 0xffff);
        }
        if (!(entry[0] & FOE_STATIC)) {
            entry[0] = (entry[0] & ~0x7fff) | (timestamp & 0x7fff);
        }
        if (!ppe_entry(s, n, found, entry, true)) {
            s->ppe[n].dma_errors++;
            return ppe_cpu(s, n, cpu, 0xffff, 0x16);
        }
        if (port == 1 && etype != 0x0800) {
            tag = etype & 0x3f;
        }
        s->ppe[n].hits++;
        s->ppe[n].bytes += len;
        trace_airoha_ppe_hit(n, found, port, len);
        airoha_eth_ppe_transmit(s, port, frame, len, tag);
        return true;
    } else {
        return ppe_cpu(s, n, cpu, 0xffff, 0x16);
    }
    if (!ppe_entry(s, n, found, entry, true)) {
        s->ppe[n].dma_errors++;
        return ppe_cpu(s, n, cpu, 0xffff, 0x16);
    }
    unsigned index = found < AIROHA_PPE_SRAM_ENTRIES ?
                     n * AIROHA_PPE_SRAM_ENTRIES + found :
                     found + AIROHA_PPE_SRAM_ENTRIES;
    unsigned packets = (entry[0] >> 8) & 0xffff;
    unsigned rate = MAX(PPE_REG(s, n, 0x228) & 0xffff, 1);

    return ppe_cpu(s, n, cpu, index, packets >= rate ? 0xf : 0xe);
}
