/*
 * AN7581 PPE tests using the Linux airoha 80-byte FOE ABI.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "libqtest-single.h"
#include "qemu/bswap.h"
#include "qobject/qdict.h"
#ifndef _WIN32
#include <poll.h>
#endif

#define FE 0x1fb50000
#define PPE(n) (FE + ((n) ? 0x1c00 : 0xc00))
#define CTRL(n) (PPE(n) + 0x31c)
#define DATA(n, w) (PPE(n) + 0x320 + (w) * 4)
#define DESC 0x81000000
#define BUF 0x81010000
#define DRAM 0x82000000
#define QDMA1 0x1fb56000

static void start(void)
{
    qtest_start("-M airoha-an7581 -smp 1 -nic none");
}

static void entry_write(unsigned ppe, unsigned index, const uint32_t *entry)
{
    for (unsigned i = 0; i < 20; i++) {
        writel(DATA(ppe, i), entry[i]);
    }
    writel(CTRL(ppe), (index << 8) | 3);
    g_assert_cmphex(readl(CTRL(ppe)) & (1u << 31), ==, 1u << 31);
}

static void entry_read(unsigned ppe, unsigned index, uint32_t *entry)
{
    writel(CTRL(ppe), (index << 8) | 1);
    for (unsigned i = 0; i < 20; i++) {
        entry[i] = readl(DATA(ppe, i));
    }
}

static void test_sram(void)
{
    uint32_t a[20], b[20];

    start();
    for (unsigned i = 0; i < 20; i++) {
        a[i] = 0x12340000 | i;
    }
    entry_write(0, 7, a);
    a[4] = 0xdeadbeef;
    entry_write(0, 8, a);
    entry_write(1, 8199, a); /* upstream uses global SRAM indices */
    entry_read(0, 7, b);
    g_assert_cmphex(b[4], ==, 0x12340004);
    entry_read(1, 8199, b);
    g_assert_cmphex(b[4], ==, 0xdeadbeef);
    writel(CTRL(0), 8); /* INIT only this bank */
    g_assert_cmphex(readl(CTRL(0)) & 8, ==, 0);
    entry_read(0, 8, b);
    g_assert_cmphex(b[4], ==, 0);
    entry_read(1, 8199, b);
    g_assert_cmphex(b[4], ==, 0xdeadbeef);
    qtest_end();
}

static void test_update(void)
{
    start();
    writel(PPE(0) + 0x374, 0x12345678);
    writel(PPE(0) + 0x370, (4 << 8) | (1 << 4) | 3);
    writel(PPE(0) + 0x374, 0);
    writel(PPE(0) + 0x370, (4 << 8) | (1 << 4) | 1);
    g_assert_cmphex(readl(PPE(0) + 0x370) & (1u << 31), ==, 1u << 31);
    g_assert_cmphex(readl(PPE(0) + 0x374), ==, 0x12345678);
    writel(PPE(1) + 0x370, (4 << 8) | (1 << 4) | 1);
    g_assert_cmphex(readl(PPE(1) + 0x374), ==, 0);
    qtest_end();
}

static void test_timestamp(void)
{
    start();
    clock_step(2000000000LL);
    g_assert_cmphex(readl(FE + 0x10) & 0xffff, ==, 2);
    writel(FE + 0x10, 0x1fffe);
    clock_step(300000000);
    g_assert_cmphex(readl(FE + 0x10), ==, 0x10001);
    qtest_end();
}

#ifndef _WIN32
static int start_socket(void)
{
    int sv[2];

    g_assert_cmpint(socketpair(AF_UNIX, SOCK_STREAM, 0, sv), ==, 0);
    global_qtest = qtest_initf("-M airoha-an7581 -smp 1 "
                               "-nic socket,fd=%d,model=wan0", sv[1]);
    close(sv[1]);
    for (unsigned i = 0; i < 8; i++) {
        writel(DESC + i * 32 + 4, 2048);
        writel(DESC + i * 32 + 8, BUF + i * 2048);
    }
    writel(QDMA1 + 0x200, DESC);
    writel(QDMA1 + 0x204, 8);
    writel(QDMA1 + 0x208, 7);
    writel(QDMA1 + 4, 4);
    return sv[0];
}

static uint16_t checksum(const uint8_t *p, unsigned len, uint32_t sum)
{
    for (unsigned i = 0; i < len; i++) {
        sum += (uint32_t)p[i] << ((i & 1) ? 0 : 8);
    }
    while (sum >> 16) {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    return ~sum;
}

static void packet_checksums(uint8_t *f)
{
    unsigned proto = f[23], len = lduw_be_p(f + 16) - 20;
    unsigned off = proto == 17 ? 40 : 50;
    uint16_t c;

    stw_be_p(f + 24, 0);
    stw_be_p(f + 24, checksum(f + 14, 20, 0));
    stw_be_p(f + off, 0);
    c = checksum(f + 34, len, proto + len +
                 (uint16_t)~checksum(f + 26, 8, 0));
    stw_be_p(f + off, c ? c : 0xffff);
}

static void packet_make(uint8_t *f, bool udp)
{
    memset(f, 0, 60);
    memset(f, 0x22, 6);
    memset(f + 6, 0x44, 6);
    stw_be_p(f + 12, 0x0800);
    f[14] = 0x45;
    stw_be_p(f + 16, udp ? 32 : 40);
    f[22] = 64;
    f[23] = udp ? 17 : 6;
    stl_be_p(f + 26, 0xc0000201);
    stl_be_p(f + 30, 0xc6336401);
    stw_be_p(f + 34, 1234);
    stw_be_p(f + 36, 5678);
    if (udp) {
        stw_be_p(f + 38, 12);
        stl_be_p(f + 42, 0xabcdef12);
    } else {
        f[46] = 0x50;
        f[47] = 0x10;
    }
    packet_checksums(f);
}

static void packet_send(int fd, const uint8_t *f)
{
    uint8_t wire[64];

    stl_be_p(wire, 60);
    memcpy(wire + 4, f, 60);
    g_assert_cmpint(send(fd, wire, sizeof(wire), 0), ==, sizeof(wire));
}

static bool wait_rx(unsigned count)
{
    gint64 deadline = g_get_monotonic_time() + 2 * G_TIME_SPAN_SECOND;

    do {
        if (readl(QDMA1 + 0x20c) == count) {
            return true;
        }
        g_usleep(1000);
    } while (g_get_monotonic_time() < deadline);
    return false;
}

static void binding(uint32_t *e, bool udp)
{
    memset(e, 0, 80);
    e[0] = (1u << 31) | (2 << 28) | (udp ? 1u << 30 : 0) | (1 << 24);
    e[1] = 0xc0000201;
    e[2] = 0xc6336401;
    e[3] = (1234 << 16) | 5678;
    e[4] = 9 << 5; /* PSE GDM4 */
    e[5] = 0x0a00020f;
    e[6] = 0xcb007101;
    e[7] = (4321 << 16) | 8765;
    e[11] = 0x08000000;
    e[12] = 0x00112233;
    e[13] = 0x44550000;
    e[14] = 0x66778899;
    e[15] = 0xaabb0000;
}

static void enable_ppe(unsigned n)
{
    writel(FE + 0x2500, (n ? 8 : 4) << 12); /* GDM4 unicast */
    writel(PPE(n) + 0x200, 1);
    writel(PPE(n) + 0x204, 1 << 13); /* IPv4 NAPT */
    writel(PPE(n) + 0x21c, (3 << 24) | (3 << 4) | 4);
    writel(PPE(n) + 0x250, 1); /* SRAM lookup */
}

static void test_nat(gconstpointer opaque)
{
    unsigned mode = GPOINTER_TO_UINT(opaque), n = mode & 1;
    bool udp = !(mode & 2), dram = mode & 4;
    uint32_t e[20];
    uint8_t packet[60], expected[60], wire[64];
    int fd = start_socket();
    struct pollfd pfd = { .fd = fd, .events = POLLIN };

    binding(e, udp);
    if (mode & 8) {
        e[4] |= 0xb8000000 | (1 << 9); /* DSCP remark, preserve ECN */
    }
    enable_ppe(n);
    if (dram) {
        uint32_t le[20];

        for (unsigned i = 0; i < 20; i++) {
            le[i] = cpu_to_le32(e[i]);
        }
        memwrite(DRAM + 9 * 80, le, sizeof(le));
        writel(PPE(n) + 0x220, DRAM);
        writel(PPE(n) + 0x250, 1 << 16);
    } else {
        entry_write(n, n * 8192 + 7, e);
    }
    packet_make(packet, udp);
    if (mode & 8) {
        packet[15] = 3;
        packet_checksums(packet);
    }
    if (mode & 16) {
        stw_be_p(packet + 40, 0); /* IPv4 UDP checksum disabled */
    }
    memcpy(expected, packet, 60);
    memcpy(expected, "\x00\x11\x22\x33\x44\x55\x66\x77\x88\x99\xaa\xbb", 12);
    expected[22]--;
    if (mode & 8) {
        expected[15] = 0xbb;
    }
    stl_be_p(expected + 26, e[5]);
    stl_be_p(expected + 30, e[6]);
    stw_be_p(expected + 34, 4321);
    stw_be_p(expected + 36, 8765);
    packet_checksums(expected);
    if (mode & 16) {
        stw_be_p(expected + 40, 0);
    }
    packet_send(fd, packet);
    g_assert_cmpint(poll(&pfd, 1, 2000), ==, 1);
    g_assert_cmpint(recv(fd, wire, 64, MSG_WAITALL), ==, 64);
    g_assert_cmpuint(ldl_be_p(wire), ==, 60);
    g_assert_cmpmem(wire + 4, 60, expected, 60);
    g_assert_cmpuint(readl(QDMA1 + 0x20c), ==, 0); /* bypass CPU */
    close(fd);
    qtest_end();
}

static void test_learn(void)
{
    uint8_t packet[60];
    uint32_t e[20], msg;
    int fd = start_socket();

    enable_ppe(1);
    writel(PPE(1) + 0x228, 2);
    packet_make(packet, true);
    packet_send(fd, packet);
    g_assert_true(wait_rx(1));
    msg = readl(DESC + 20);
    g_assert_cmphex((msg >> 16) & 31, ==, 0xe);
    g_assert_cmpuint(msg & 0xffff, >=, 8192);
    entry_read(1, msg & 0xffff, e);
    g_assert_cmpuint((e[0] >> 28) & 3, ==, 1);
    g_assert_cmphex(e[1], ==, 0xc0000201);
    g_assert_cmphex(e[3], ==, (1234 << 16) | 5678);
    packet_send(fd, packet);
    g_assert_true(wait_rx(2));
    g_assert_cmphex((readl(DESC + 52) >> 16) & 31, ==, 0xf);
    close(fd);
    qtest_end();
}

static void test_fallback(gconstpointer opaque)
{
    unsigned mode = GPOINTER_TO_UINT(opaque);
    uint8_t packet[60], received[60];
    uint32_t e[20];
    int fd = start_socket();
    struct pollfd pfd = { .fd = fd, .events = POLLIN };

    enable_ppe(0);
    binding(e, true);
    entry_write(0, 7, e);
    packet_make(packet, true);
    switch (mode) {
    case 0: /* Disabled PPE */
        writel(PPE(0) + 0x200, 0);
        break;
    case 1: /* GDM bypass */
        writel(FE + 0x2500, 5 << 12);
        break;
    case 2: /* Fragment */
        stw_be_p(packet + 20, 0x2000);
        packet_checksums(packet);
        break;
    case 3: /* TTL exhausted */
        packet[22] = 1;
        packet_checksums(packet);
        break;
    case 4: /* Unsupported output action */
        e[0] |= 1 << 22; /* PPPoE */
        entry_write(0, 7, e);
        break;
    case 5: /* Truncated UDP */
        stw_be_p(packet + 38, 13);
        packet_checksums(packet);
        break;
    case 6: /* Wrong transport: UDP must not match a TCP binding */
        e[0] &= ~(1u << 30);
        entry_write(0, 7, e);
        break;
    case 7: /* DRAM DMA error */
        writel(PPE(0) + 0x250, 1 << 16);
        writel(PPE(0) + 0x220, 0x50000000);
        break;
    case 8: /* No space: disabled tables */
        writel(PPE(0) + 0x250, 0);
        break;
    case 9: /* Bad IP checksum: alert CPU */
        packet[24] ^= 1;
        break;
    case 10: /* Bad UDP checksum: alert CPU */
        packet[40] ^= 1;
        break;
    case 11: /* MTU */
        writel(PPE(0) + 0x310, 40 << 16);
        break;
    case 12:
        e[10] |= 1 << 6; /* tunnel action */
        entry_write(0, 7, e);
        break;
    case 13:
        e[10] |= 1 << 7; /* DPI action */
        entry_write(0, 7, e);
        break;
    case 14:
        e[4] = 1 << 5;
        e[11] = 0x86dd0000; /* IPv6 EtherType is not a DSA port mask */
        entry_write(0, 7, e);
        break;
    }
    packet_send(fd, packet);
    g_assert_true(wait_rx(1));
    memread(BUF, received, 60);
    g_assert_cmpmem(received, 60, packet, 60);
    g_assert_cmpint(poll(&pfd, 1, 0), ==, 0);
    close(fd);
    qtest_end();
}

static void test_aging(void)
{
    uint32_t e[20], out[20];

    start();
    enable_ppe(0);
    binding(e, true);
    e[0] &= ~(1u << 31);
    entry_write(0, 7, e);
    writel(PPE(0) + 0x21c, (3 << 24) | (1 << 10));
    writel(PPE(0) + 0x23c, 2);
    clock_step(1000000000LL);
    entry_read(0, 7, out);
    g_assert_cmpuint((out[0] >> 28) & 3, ==, 2);
    clock_step(1000000000LL);
    entry_read(0, 7, out);
    g_assert_cmpuint((out[0] >> 28) & 3, ==, 0);
    e[0] |= 1u << 31; /* static entries do not age */
    entry_write(0, 7, e);
    clock_step(10000000000LL);
    entry_read(0, 7, out);
    g_assert_cmpuint((out[0] >> 28) & 3, ==, 2);
    qtest_end();
}

static void test_reset(void)
{
    uint32_t e[20], out[20];

    start();
    binding(e, true);
    entry_write(0, 7, e);
    writel(0x1fb00834, 1 << 21); /* FE reset */
    writel(CTRL(0), (7 << 8) | 3); /* ignored while held in reset */
    writel(0x1fb00834, 0);
    entry_read(0, 7, out);
    g_assert_cmpuint(out[0], ==, 0);
    qtest_end();
}

static void test_learn_bind(void)
{
    uint8_t packet[60], wire[64];
    uint32_t e[20], index;
    int fd = start_socket();
    struct pollfd pfd = { .fd = fd, .events = POLLIN };
    QDict *rsp;
    const char *stats;

    enable_ppe(0);
    packet_make(packet, true);
    packet_send(fd, packet);
    g_assert_true(wait_rx(1));
    index = readl(DESC + 20) & 0xffff;
    /* Reproduce the driver's CPU-reason -> FOE index -> bind sequence. */
    binding(e, true);
    entry_write(0, index, e);
    packet_send(fd, packet);
    g_assert_cmpint(poll(&pfd, 1, 2000), ==, 1);
    g_assert_cmpint(recv(fd, wire, 64, MSG_WAITALL), ==, 64);
    g_assert_cmpuint(readl(QDMA1 + 0x20c), ==, 1);
    rsp = qmp("{'execute':'qom-get','arguments':"
              "{'path':'/machine/soc/eth','property':'ppe-stats'}}");
    stats = qdict_get_str(rsp, "return");
    g_assert_nonnull(strstr(stats, "\"hits\":1"));
    g_assert_nonnull(strstr(stats, "\"learned\":1"));
    qobject_unref(rsp);
    close(fd);
    qtest_end();
}

static void test_lan_wan(gconstpointer opaque)
{
    bool to_lan = GPOINTER_TO_INT(opaque);
    int wan[2], lan[2], input, output;
    uint8_t packet[60], wire[64];
    uint32_t e[20];
    struct pollfd pfd;

    g_assert_cmpint(socketpair(AF_UNIX, SOCK_STREAM, 0, wan), ==, 0);
    g_assert_cmpint(socketpair(AF_UNIX, SOCK_STREAM, 0, lan), ==, 0);
    global_qtest = qtest_initf("-M airoha-an7581 -smp 1 "
        "-nic socket,fd=%d,model=wan0 -nic socket,fd=%d,model=lan1",
        wan[1], lan[1]);
    close(wan[1]);
    close(lan[1]);
    input = to_lan ? wan[0] : lan[0];
    output = to_lan ? lan[0] : wan[0];
    pfd.fd = output;
    pfd.events = POLLIN;
    enable_ppe(0);
    if (!to_lan) {
        writel(FE + 0x500, 4 << 12);
        /* Make the DSA switch forward ingress port 1 to CPU port 6. */
        writel(0x1fb5a104, (1 << 22));
        writel(0x1fb5fc10, 2); /* special tag on CPU receive */
    }
    binding(e, true);
    if (to_lan) {
        e[4] = (1 << 5) | (1 << 10) | 1;
        e[11] = 0x80020000; /* upstream DSA egress tag: port 1 */
    }
    entry_write(0, 7, e);
    packet_make(packet, true);
    packet_send(input, packet);
    g_assert_cmpint(poll(&pfd, 1, 2000), ==, 1);
    g_assert_cmpint(recv(output, wire, 64, MSG_WAITALL), ==, 64);
    g_assert_cmpuint(ldl_be_p(wire), ==, 60);
    g_assert_cmphex((uint32_t)ldl_be_p(wire + 30), ==, e[5]);
    g_assert_cmphex((uint32_t)ldl_be_p(wire + 34), ==, e[6]);
    g_assert_cmpuint(wire[26], ==, 63);
    close(wan[0]);
    close(lan[0]);
    qtest_end();
}

static void test_drop(void)
{
    uint8_t packet[60];
    int fd = start_socket();
    struct pollfd pfd = { .fd = fd, .events = POLLIN };
    QDict *rsp;

    enable_ppe(0);
    writel(PPE(0) + 0x200, 1 | (1 << 3));
    packet_make(packet, true);
    packet[24] ^= 1;
    packet_send(fd, packet);
    g_usleep(20000);
    g_assert_cmpint(poll(&pfd, 1, 0), ==, 0);
    g_assert_cmpuint(readl(QDMA1 + 0x20c), ==, 0);
    rsp = qmp("{'execute':'qom-get','arguments':"
              "{'path':'/machine/soc/eth','property':'ppe-stats'}}");
    g_assert_nonnull(strstr(qdict_get_str(rsp, "return"), "\"dropped\":1"));
    qobject_unref(rsp);
    close(fd);
    qtest_end();
}

static void test_ttl_zero_drop(void)
{
    uint8_t packet[60];
    int fd = start_socket();
    QDict *rsp;
    gint64 deadline = g_get_monotonic_time() + 2 * G_TIME_SPAN_SECOND;
    bool dropped = false;

    enable_ppe(0);
    writel(PPE(0) + 0x200, 1 | (1 << 4));
    packet_make(packet, true);
    packet[22] = 0;
    packet_checksums(packet);
    packet_send(fd, packet);
    do {
        rsp = qmp("{'execute':'qom-get','arguments':"
                  "{'path':'/machine/soc/eth','property':'ppe-stats'}}");
        dropped = strstr(qdict_get_str(rsp, "return"), "\"dropped\":1") != NULL;
        qobject_unref(rsp);
    } while (!dropped && g_get_monotonic_time() < deadline);
    g_assert_true(dropped);
    g_assert_cmpuint(readl(QDMA1 + 0x20c), ==, 0);
    close(fd);
    qtest_end();
}
#endif

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/airoha/ppe/sram", test_sram);
    qtest_add_func("/airoha/ppe/update", test_update);
    qtest_add_func("/airoha/ppe/timestamp", test_timestamp);
#ifndef _WIN32
    qtest_add_data_func("/airoha/ppe/nat-udp-sram0",
                        GUINT_TO_POINTER(0), test_nat);
    qtest_add_data_func("/airoha/ppe/nat-udp-sram1",
                        GUINT_TO_POINTER(1), test_nat);
    qtest_add_data_func("/airoha/ppe/nat-tcp-sram0",
                        GUINT_TO_POINTER(2), test_nat);
    qtest_add_data_func("/airoha/ppe/nat-udp-dram",
                        GUINT_TO_POINTER(4), test_nat);
    qtest_add_data_func("/airoha/ppe/nat-dscp", GUINT_TO_POINTER(8), test_nat);
    qtest_add_data_func("/airoha/ppe/nat-udp-zero-checksum",
                        GUINT_TO_POINTER(16), test_nat);
    qtest_add_func("/airoha/ppe/learn", test_learn);
    qtest_add_func("/airoha/ppe/learn-bind-stats", test_learn_bind);
    qtest_add_func("/airoha/ppe/aging", test_aging);
    qtest_add_func("/airoha/ppe/reset", test_reset);
    qtest_add_func("/airoha/ppe/drop-checksum", test_drop);
    qtest_add_func("/airoha/ppe/drop-ttl-zero", test_ttl_zero_drop);
    qtest_add_data_func("/airoha/ppe/lan-to-wan",
                        GUINT_TO_POINTER(0), test_lan_wan);
    qtest_add_data_func("/airoha/ppe/wan-to-lan",
                        GUINT_TO_POINTER(1), test_lan_wan);
    for (unsigned i = 0; i < 15; i++) {
        g_autofree char *name = g_strdup_printf("/airoha/ppe/fallback-%u", i);

        qtest_add_data_func(name, GUINT_TO_POINTER(i), test_fallback);
    }
#endif
    return g_test_run();
}
