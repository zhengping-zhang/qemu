/*
 * AN7581 peripheral register and DMA regression tests.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "libqtest-single.h"
#include "qemu/bswap.h"
#include "qobject/qdict.h"
#ifndef _WIN32
#include <poll.h>
#endif

#define SCU     0x1fb00000
#define WDT     0x1fbf0100
#define I2C0    0x1fbf8000
#define I2C1    0x1fbf8100
#define QDMA    0x1fb54000
#define SNFI    0x1fa11000
#define MSDC    0x1fa0e000
#define GSW     0x1fb58000
#define SFC     0x1fa10000
#define DESC    0x81000000
#define IRQ0    0x81010000
#define IRQ1    0x81020000

static void start(void)
{
    qtest_start("-M airoha-an7581,i2c-eeprom=on -smp 1 -nic none "
                "-watchdog-action none");
}

static void test_watchdog_rebase(void)
{
    start();
    writel(WDT + 0x2c, 1500000); /* 10ms at 150MHz */
    writel(WDT, 1 << 5);
    clock_step(2000000);
    g_assert_cmpuint(readl(WDT + 0x30), ==, 1200000);
    writel(WDT + 0x34, 100);
    clock_step(1000000);
    g_assert_cmpuint(readl(WDT + 0x30), ==, 1050000);
    qtest_end();
}

static void test_i2c_disabled(void)
{
    start();
    writel(I2C0 + 0x44, 0x11); /* START, while disabled */
    writel(I2C0 + 0x50, 0xa0);
    writel(I2C0 + 0x44, 0x21); /* address EEPROM */
    g_assert_cmphex(readl(I2C0 + 0x44) & 0xff0000, ==, 0);
    qtest_end();
}

static void test_i2c_readonly(void)
{
    start();
    g_assert_cmphex(readl(I2C0 + 0x40), ==, 0x800c);
    writel(I2C0 + 0x40, 0);
    g_assert_cmphex(readl(I2C0 + 0x40), ==, 0x800c);
    writel(I2C0 + 0x44, 0xff0000);
    g_assert_cmphex(readl(I2C0 + 0x44) & 0xff0000, ==, 0);
    qtest_end();
}

static void test_i2c_reset_lines(void)
{
    start();
    writel(I2C0 + 0x50, 0x11223344);
    writel(I2C1 + 0x50, 0xaabbccdd);
    writel(SCU + 0x834, 1 << 16);
    writel(SCU + 0x834, 0);
    g_assert_cmphex(readl(I2C0 + 0x50), ==, 0);
    g_assert_cmphex(readl(I2C1 + 0x50), ==, 0xaabbccdd);
    writel(SCU + 0x830, 1 << 6);
    writel(SCU + 0x830, 0);
    g_assert_cmphex(readl(I2C1 + 0x50), ==, 0);
    qtest_end();
}

static void test_i2c_interrupt_status(void)
{
    start();
    writel(I2C0 + 0x40, 2);
    writel(I2C0 + 0x44, 0x11);
    g_assert_cmphex(readl(I2C0 + 0x60), ==, 1);
    writel(I2C0 + 0x60, 1); /* status is RO */
    g_assert_cmphex(readl(I2C0 + 0x60), ==, 1);
    writel(I2C0 + 0x64, 1);
    g_assert_cmphex(readl(I2C0 + 0x60), ==, 0);
    qtest_end();
}

static void setup_tx(uint32_t ctrl)
{
    writel(DESC, 0);
    writel(DESC + 4, ctrl);
    writel(QDMA + 0x100, DESC);
}

static void test_qdma_disabled(void)
{
    start();
    setup_tx(0);
    writel(QDMA + 4, 0);
    writel(QDMA + 0x108, 1);
    g_assert_cmpuint(readl(QDMA + 0x10c), ==, 0);
    writel(QDMA + 4, 1 | (1 << 6));
    g_assert_cmpuint(readl(QDMA + 0x10c), ==, 1);
    g_assert_cmphex(readl(DESC + 4), ==, 0x80000000);
    qtest_end();
}

static void test_qdma_ownership(void)
{
    start();
    setup_tx(0x80000000);
    writel(QDMA + 4, 1 | (1 << 7));
    writel(QDMA + 0x108, 1);
    g_assert_cmpuint(readl(QDMA + 0x10c), ==, 0);
    writel(DESC + 4, 0);
    writel(QDMA + 0x108, 1);
    g_assert_cmpuint(readl(QDMA + 0x10c), ==, 1);
    g_assert_cmphex(readl(DESC + 4), ==, 0); /* TX_WB_DONE off */
    qtest_end();
}

static void test_qdma_irq_selection(void)
{
    start();
    setup_tx(0);
    writel(IRQ0, 0xff);
    writel(IRQ1, 0xff);
    writel(QDMA + 0x50, IRQ0);
    writel(QDMA + 0x54, 8);
    writel(QDMA + 0x48, IRQ1);
    writel(QDMA + 0x4c, 8);
    writel(QDMA + 0x104, 1 << 4);
    writel(QDMA + 4, 1 | (1 << 20));
    writel(QDMA + 0x108, 1);
    g_assert_cmphex(readl(IRQ0), ==, 0xff);
    g_assert_cmphex(readl(IRQ1), ==, 0x80000000);
    g_assert_cmphex(readl(QDMA + 0x68), ==, 0x10000);
    qtest_end();
}

static void test_qdma_irq_full(void)
{
    start();
    setup_tx(0);
    writel(DESC + 32 + 4, 0);
    writel(QDMA + 0x50, IRQ0);
    writel(QDMA + 0x54, 1);
    writel(QDMA + 4, 1 | (1 << 19));
    writel(QDMA + 0x108, 2);
    g_assert_cmpuint(readl(QDMA + 0x10c), ==, 1);
    g_assert_cmphex(readl(IRQ0), ==, 0x80000000);
    writel(QDMA + 0x58, 1);
    g_assert_cmpuint(readl(QDMA + 0x10c), ==, 2);
    g_assert_cmphex(readl(IRQ0), ==, 0x80000001);
    qtest_end();
}

static void test_qdma_completion_error(void)
{
    start();
    setup_tx(0);
    writel(QDMA + 0x50, 0x60000000); /* completion target is unmapped */
    writel(QDMA + 0x54, 8);
    writel(QDMA + 4, 1 | (1 << 6) | (1 << 7) | (1 << 19));
    writel(QDMA + 0x108, 1);
    g_assert_cmpuint(readl(QDMA + 0x10c), ==, 0);
    g_assert_cmphex(readl(DESC + 4), ==, 0);
    g_assert_cmpuint(readl(QDMA + 0x5c), ==, 0);
    writel(QDMA + 0x50, IRQ0);
    writel(QDMA + 0x108, 1);
    g_assert_cmpuint(readl(QDMA + 0x10c), ==, 1);
    g_assert_cmphex(readl(DESC + 4), ==, 0x80000000);
    g_assert_cmphex(readl(IRQ0), ==, 0x80000000);
    qtest_end();
}

static void test_qdma_sentinel(void)
{
    start();
    writel(QDMA + 0x100, DESC);
    writel(DESC + 255 * 32 + 4, 0);
    writel(QDMA + 0x50, IRQ0);
    writel(QDMA + 0x54, 8);
    writel(QDMA + 0x10c, 255);
    writel(QDMA + 4, 1 | (1 << 19));
    writel(QDMA + 0x108, 256);
    g_assert_cmphex(readl(IRQ0), ==, 0x800000ff);
    qtest_end();
}

static void test_snfi_read_clear(void)
{
    start();
    writel(SNFI + 0x510, 3);
    writel(SNFI + 0x53c, 4);
    writel(SNFI + 0x80, DESC);
    writel(SNFI + 8, 1 << 8);
    g_assert_cmphex(readl(SNFI + 0x14), ==, 1 << 6);
    g_assert_cmphex(readl(SNFI + 0x14), ==, 0);
    qtest_end();
}

static void snfi_op(unsigned op, unsigned len)
{
    writel(SFC + 0x28, (op << 9) | len);
    writel(SFC + 0x30, 1);
}

static void snfi_byte(unsigned op, uint8_t byte)
{
    snfi_op(op, 1);
    writel(SFC + 0x38, byte);
}

static void test_snfi_feature_address(void)
{
    start();
    snfi_op(1, 1); /* CS low */
    snfi_byte(8, 0x0f); /* GET FEATURE */
    snfi_byte(0x11, 0xc0); /* prplOS feature-address phase */
    snfi_op(0xc, 1);
    g_assert_cmphex(readl(SFC + 0x44), ==, 0);
    snfi_op(0, 1);
    qtest_end();
}

static void test_snfi_byte_lanes(void)
{
    start();
    writeb(SNFI + 0x14, 0x40); /* RC register cannot be synthesized */
    g_assert_cmphex(readl(SNFI + 0x14), ==, 0);
    writel(SNFI + 0x510, 3);
    writel(SNFI + 0x53c, 4);
    writel(SNFI + 0x80, DESC);
    writeb(SNFI + 9, 1); /* NFI_CON.RD_TRIG byte lane */
    g_assert_cmphex(readl(SNFI + 0x550) & (1 << 25), ==, 1 << 25);
    writeb(SNFI + 0x553, 2); /* W1C READ_FROM_CACHE_DONE */
    g_assert_cmphex(readl(SNFI + 0x550) & (1 << 25), ==, 0);
    qtest_end();
}

static void test_qdma_pending_timer(void)
{
    start();
    setup_tx(0);
    writel(QDMA + 0x50, IRQ0);
    writel(QDMA + 0x54, (2 << 16) | 8);
    writel(QDMA + 0x60, 5); /* 100us */
    writel(QDMA + 4, 1 | (1 << 19));
    writel(QDMA + 0x108, 1);
    g_assert_cmphex(readl(QDMA + 0x20) & 1, ==, 0);
    clock_step(99999);
    g_assert_cmphex(readl(QDMA + 0x20) & 1, ==, 0);
    clock_step(1);
    g_assert_cmphex(readl(QDMA + 0x20) & 1, ==, 1);
    qtest_end();
}

static void test_msdc_reset_values(void)
{
    start();
    g_assert_cmphex(readl(MSDC), ==, 0x02000099);
    g_assert_cmphex(readl(MSDC + 0x98), ==, 0x6008);
    g_assert_cmphex(readl(MSDC + 0x9c), ==, 4);
    qtest_end();
}

static void test_msdc_byte_enable(void)
{
    start();
    writel(MSDC + 0x10, 0x12345678);
    writeb(MSDC + 0x11, 0xab);
    g_assert_cmphex(readl(MSDC + 0x10), ==, 0x1234ab78);
    qtest_end();
}

static void test_device_reset_values(void)
{
    start();
    g_assert_cmphex(readl(QDMA), ==, 0x106);
    g_assert_cmphex(readl(QDMA + 4), ==, 0x100800f0);
    g_assert_cmphex(readl(SNFI), ==, 0x20);
    g_assert_cmphex(readl(SNFI + 0x20), ==, 0x45);
    g_assert_cmphex(readl(GSW + 0x4fe0), ==, 0x800000f0);
    qtest_end();
}

static void msdc_cmd(unsigned cmd, unsigned arg, unsigned extra)
{
    g_test_message("MMC CMD%u arg 0x%x", cmd, arg);
    writel(MSDC + 0xc, 0xffffffff);
    writel(MSDC + 0x38, arg);
    writel(MSDC + 0x34, cmd | extra);
    g_assert_cmphex(readl(MSDC + 0xc) & (1 << 9), ==, 0);
}

static char *start_emmc(void)
{
    char *path;
    int fd = g_file_open_tmp("airoha-emmc-XXXXXX", &path, NULL);
    uint8_t sector[512];
    g_autofree char *args = NULL;

    g_assert_cmpint(fd, >=, 0);
    g_assert_cmpint(ftruncate(fd, 136 * 1024 * 1024), ==, 0);
    memset(sector, 0x5a, sizeof(sector));
    g_assert_cmpint(lseek(fd, 8 * 1024 * 1024, SEEK_SET), >=, 0);
    g_assert_cmpint(write(fd, sector, sizeof(sector)), ==, sizeof(sector));
    close(fd);
    args = g_strdup_printf("-M airoha-an7581 -smp 1 -nic none "
                           "-drive if=sd,format=raw,file=%s", path);
    qtest_start(args);
    msdc_cmd(0, 0, 0);
    clock_step(1000000);
    msdc_cmd(1, 0x40ff8000, 3 << 7);
    msdc_cmd(2, 0, 2 << 7);
    msdc_cmd(3, 1 << 16, 1 << 7);
    msdc_cmd(7, 1 << 16, 7 << 7);
    msdc_cmd(16, 512, 1 << 7);
    writel(MSDC, readl(MSDC) & ~(1 << 3));
    return path;
}

static void test_msdc_basic_dma(void)
{
    g_autofree char *path = start_emmc();
    uint8_t buf[512];

    msdc_cmd(17, 0, (1 << 7) | (1 << 11) | (512 << 16));
    writel(MSDC + 0x90, DESC);
    writel(MSDC + 0xa8, 512);
    writel(MSDC + 0x98, 0x6009);
    g_assert_cmphex(readl(MSDC + 0xc) & 0x7000, ==, 0x3000);
    memread(DESC, buf, sizeof(buf));
    for (int i = 0; i < sizeof(buf); i++) {
        g_assert_cmphex(buf[i], ==, 0x5a);
    }
    qtest_end();
    unlink(path);
}

static void test_msdc_bad_dma(void)
{
    g_autofree char *path = start_emmc();

    msdc_cmd(17, 0, (1 << 7) | (1 << 11) | (512 << 16));
    writel(MSDC + 0x90, 0x60000000); /* unmapped */
    writel(MSDC + 0xa8, 512);
    writel(MSDC + 0x98, 0x6009);
    g_assert_cmphex(readl(MSDC + 0xc) & 0x5000, ==, 0x4000);
    qtest_end();
    unlink(path);
}

static void test_msdc_short_chain(void)
{
    g_autofree char *path = start_emmc();

    msdc_cmd(17, 0, (1 << 7) | (1 << 11) | (512 << 16));
    writel(DESC, 3); /* HWO + BDP */
    writel(DESC + 8, DESC + 0x1000);
    writel(DESC + 0x1000, 1); /* EOL */
    writel(DESC + 0x1008, DESC + 0x2000);
    writel(DESC + 0x100c, 256); /* only half a sector */
    writel(MSDC + 0x90, DESC);
    writel(MSDC + 0x98, 0x6109);
    g_assert_cmphex(readl(MSDC + 0xc) & 0x5000, ==, 0x4000);
    qtest_end();
    unlink(path);
}

static void msdc_descriptor_case(unsigned which)
{
    g_autofree char *path = start_emmc();
    uint32_t expected = 0x3000;

    msdc_cmd(17, 0, (1 << 7) | (1 << 11) | (512 << 16));
    /* Hand-calculated checksums: byte sums of each descriptor equal 0xff. */
    writel(DESC, which == 1 ? 3 : which == 3 ? 2 : 0x6b03);
    writel(DESC + 8, DESC + 0x1000);
    writel(DESC + 0x1000, which == 2 ? 1 : 0x5b01);
    writel(DESC + 0x1008, DESC + 0x2000);
    writel(DESC + 0x100c, 512);
    writel(MSDC + 0x9c, which == 3 ? 4 : 6);
    writel(MSDC + 0x90, DESC);
    writel(MSDC + 0x98, 0x6109);
    if (which == 1) {
        expected = 1 << 18;
    } else if (which == 2) {
        expected = 1 << 17;
    } else if (which == 3) {
        expected = 1 << 6;
    }
    g_assert_cmphex(readl(MSDC + 0xc) & 0x67040, ==, expected);
    if (!which) {
        g_assert_cmphex(readl(DESC) & 1, ==, 0);
        g_assert_cmphex(readl(DESC + 0x2000), ==, 0x5a5a5a5a);
    }
    qtest_end();
    unlink(path);
}

static void test_msdc_descriptor(void)
{
    msdc_descriptor_case(0);
}

static void test_msdc_gpd_checksum(void)
{
    msdc_descriptor_case(1);
}

static void test_msdc_bd_checksum(void)
{
    msdc_descriptor_case(2);
}

static void test_msdc_ownership(void)
{
    msdc_descriptor_case(3);
}

static void test_watchdog_clock_change(void)
{
    start();
    writel(WDT + 0x2c, 1500000);
    writel(WDT, 1 << 5);
    clock_step(2000000);
    writel(0x1fa201bc, 3); /* bus 150MHz, timer 75MHz */
    clock_step(2000000);
    g_assert_cmpuint(readl(WDT + 0x30), ==, 1050000);
    qtest_end();
}

static void test_i2c_reset_held(void)
{
    start();
    writel(SCU + 0x834, 1 << 16);
    writel(I2C0 + 0x40, 2);
    writel(I2C0 + 0x50, 0xa0);
    writel(I2C0 + 0x44, 0x11);
    writel(I2C0 + 0x44, 0x21);
    g_assert_cmphex(readl(I2C0 + 0x44) & 0xff0000, ==, 0);
    writel(SCU + 0x834, 0);
    writel(I2C0 + 0x40, 2);
    writel(I2C0 + 0x44, 0x11);
    writel(I2C0 + 0x50, 0xa0);
    writel(I2C0 + 0x44, 0x21);
    g_assert_cmphex(readl(I2C0 + 0x44) & 0xff0000, ==, 0x10000);
    qtest_end();
}

static void test_i2c_repeated_start(void)
{
    start();
    writel(I2C0 + 0x40, 2);
    writel(I2C0 + 0x44, 0x11);
    writel(I2C0 + 0x50, 0xa0);
    writel(I2C0 + 0x44, 0x21);
    writel(I2C0 + 0x50, 0xab10); /* EEPROM address 0x10, data 0xab */
    writel(I2C0 + 0x44, 0x121);
    g_assert_cmphex(readl(I2C0 + 0x44) & 0xff0000, ==, 0x30000);
    writel(I2C0 + 0x44, 0x31);
    writel(I2C0 + 0x44, 0x11);
    writel(I2C0 + 0x50, 0xa0);
    writel(I2C0 + 0x44, 0x21);
    writel(I2C0 + 0x50, 0x10);
    writel(I2C0 + 0x44, 0x21);
    writel(I2C0 + 0x44, 0x11); /* repeated START, no STOP */
    writel(I2C0 + 0x50, 0xa1);
    writel(I2C0 + 0x44, 0x21);
    writel(I2C0 + 0x44, 0x41);
    g_assert_cmphex(readl(I2C0 + 0x50) & 0xff, ==, 0xab);
    writel(I2C0 + 0x44, 0x31);
    qtest_end();
}

static void snfi_command(uint8_t cmd, const uint8_t *data, unsigned len)
{
    snfi_op(1, 1);
    snfi_byte(8, cmd);
    for (unsigned i = 0; i < len; i++) {
        snfi_byte(8, data[i]);
    }
    snfi_op(0, 1);
}

static uint8_t snfi_status(void)
{
    uint8_t val;

    snfi_op(1, 1);
    snfi_byte(8, 0x0f);
    snfi_byte(8, 0xc0);
    snfi_op(0xc, 1);
    val = readl(SFC + 0x44);
    snfi_op(0, 1);
    return val;
}

static void test_nand_readonly(void)
{
    char *path;
    int fd = g_file_open_tmp("airoha-nand-XXXXXX", &path, NULL);
    g_autofree char *args = NULL;
    const uint8_t unlock[] = { 0xa0, 0 };
    const uint8_t data[] = { 0, 0, 0xaa };
    const uint8_t row[] = { 0, 0, 0 };

    g_assert_cmpint(fd, >=, 0);
    g_assert_cmpint(ftruncate(fd, 0x8400000), ==, 0);
    close(fd);
    args = g_strdup_printf("-M airoha-an7581 -smp 1 -nic none "
                           "-drive if=mtd,format=raw,readonly=on,file=%s",
                           path);
    qtest_start(args);
    snfi_command(0x1f, unlock, sizeof(unlock));
    snfi_command(0x06, NULL, 0);
    snfi_command(0x02, data, sizeof(data));
    snfi_command(0x10, row, sizeof(row));
    g_assert_cmphex(snfi_status() & 0xa, ==, 8); /* PFAIL, WEL cleared */
    snfi_command(0x06, NULL, 0);
    snfi_command(0xd8, row, sizeof(row));
    g_assert_cmphex(snfi_status() & 6, ==, 4); /* EFAIL, WEL cleared */
    qtest_end();
    unlink(path);
    g_free(path);
}

static void test_pcie_reset_values(void)
{
    start();
    g_assert_cmphex(readl(0x1fc00148), ==, 0x8708);
    writel(0x1fc00148, 4); /* reset bridge: self-clearing */
    g_assert_cmphex(readl(0x1fc00148) & 4, ==, 0);
    qtest_end();
}

static void test_migration_blocked(void)
{
    QDict *rsp;
    QDict *err;

    start();
    rsp = qmp("{'execute':'migrate', 'arguments':"
              "{'uri':'exec:cat > /dev/null'}}");
    err = qdict_get_qdict(rsp, "error");
    g_assert_nonnull(err);
    g_assert_nonnull(strstr(qdict_get_str(err, "desc"), "airoha-an7581"));
    qobject_unref(rsp);
    qtest_end();
}

static void test_reset_byte_lanes(void)
{
    start();
    writel(WDT + 0x2c, 12345);
    writeb(SCU + 0x835, 1); /* Timer reset, byte lane 1 */
    g_assert_cmphex(readl(WDT + 0x2c), ==, 0xffffffff);
    writel(SCU + 0x834, 0);
    writel(WDT + 0x2c, 23456);
    g_assert_cmpuint(readl(WDT + 0x2c), ==, 23456);
    writel(SCU + 0x834, 1 << 8);
    writeb(SCU + 0x835, 0);
    writel(WDT + 0x2c, 34567);
    g_assert_cmpuint(readl(WDT + 0x2c), ==, 34567);
    qtest_end();
}

static void test_msdc_top_reset_held(void)
{
    start();
    writel(SCU + 0x830, 1 << 25);
    writel(0x1fa0c004, 0x1234);
    writel(SCU + 0x830, 0);
    g_assert_cmphex(readl(0x1fa0c004), ==, 0);
    qtest_end();
}

#ifndef _WIN32
static int start_net(const char *model)
{
    int sv[2];

    g_assert_cmpint(socketpair(AF_UNIX, SOCK_STREAM, 0, sv), ==, 0);
    global_qtest = qtest_initf("-M airoha-an7581 -smp 1 "
                               "-nic socket,fd=%d,model=%s", sv[1], model);
    close(sv[1]);
    return sv[0];
}

static void net_send_frame(int fd)
{
    uint8_t packet[64] = { 0 };

    stl_be_p(packet, 60);
    memset(packet + 4, 0xff, 6);
    packet[10] = 2;
    packet[16] = 0x88;
    packet[17] = 0xb5;
    packet[18] = 0x42;
    g_assert_cmpint(send(fd, packet, sizeof(packet), 0), ==, sizeof(packet));
}

static bool wait_reg(uint64_t addr, uint32_t value)
{
    gint64 deadline = g_get_monotonic_time() + 2 * G_TIME_SPAN_SECOND;

    do {
        if (readl(addr) == value) {
            return true;
        }
        g_usleep(1000);
    } while (g_get_monotonic_time() < deadline);
    return false;
}

static void test_qdma_rx_offset(void)
{
    int fd = start_net("wan0");
    const uint64_t q = QDMA + 0x2000;

    writel(DESC + 4, 2048);
    writel(DESC + 8, IRQ0);
    writel(IRQ0, 0xa5a5a5a5);
    writel(q + 0x200, DESC);
    writel(q + 0x204, 4);
    writel(q + 0x208, 3);
    writel(q + 4, 0x80000004); /* RX enabled with two-byte offset */
    net_send_frame(fd);
    g_assert_true(wait_reg(q + 0x20c, 1));
    g_assert_cmphex(readw(IRQ0), ==, 0xa5a5);
    g_assert_cmphex(readb(IRQ0 + 2), ==, 0xff);
    g_assert_cmphex(readb(IRQ0 + 16), ==, 0x42);
    writel(DESC + 32 + 4, 2048);
    writel(DESC + 32 + 8, IRQ1);
    writel(q + 4, 0);
    net_send_frame(fd);
    g_usleep(20000);
    g_assert_cmpuint(readl(q + 0x20c), ==, 1);
    close(fd);
    qtest_end();
}

static void test_gsw_mib_control(void)
{
    int fd = start_net("lan1");

    net_send_frame(fd);
    g_assert_true(wait_reg(GSW + 0x4170, 1));
    writel(GSW + 0x4fe0, 0);
    net_send_frame(fd);
    g_usleep(20000);
    g_assert_cmpuint(readl(GSW + 0x4170), ==, 0);
    writel(GSW + 0x4fe0, 0x800000f0);
    net_send_frame(fd);
    g_assert_true(wait_reg(GSW + 0x4170, 1));
    writel(GSW + 0x4fe0, 0x800200f0); /* clear port1 */
    g_assert_cmpuint(readl(GSW + 0x4170), ==, 0);
    g_assert_cmphex(readl(GSW + 0x4fe0), ==, 0x800000f0);
    close(fd);
    qtest_end();
}

static void test_qdma_scatter_backpressure(void)
{
    int fd = start_net("wan0");
    const uint64_t q = QDMA + 0x2000;
    uint8_t frame[60];
    uint8_t received[64];
    struct pollfd pfd = { .fd = fd, .events = POLLIN };
    struct timeval timeout = { .tv_sec = 2 };

    g_assert_cmpint(setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout,
                              sizeof(timeout)), ==, 0);

    for (unsigned i = 0; i < sizeof(frame); i++) {
        frame[i] = i;
    }
    memset(frame, 0xff, 6);
    frame[6] = 2;
    frame[12] = 0x88;
    frame[13] = 0xb5;
    memwrite(IRQ1 + 0x1000, frame, sizeof(frame));
    writel(DESC + 4, (1 << 29) | 32);
    writel(DESC + 8, IRQ1 + 0x1000);
    writel(DESC + 20, 9 << 20);
    writel(DESC + 32 + 4, 28);
    writel(DESC + 32 + 8, IRQ1 + 0x1020);
    writel(q + 0x100, DESC);
    writel(q + 0x50, IRQ0);
    writel(q + 0x54, 1);
    writel(q + 4, 1 | (1 << 6) | (1 << 19));
    writel(q + 0x108, 2);
    g_assert_cmpuint(readl(q + 0x10c), ==, 1);
    g_assert_cmpint(poll(&pfd, 1, 0), ==, 0);
    writel(q + 0x58, 1);
    g_assert_cmpuint(readl(q + 0x10c), ==, 2);
    g_assert_cmpint(poll(&pfd, 1, 2000), ==, 1);
    g_assert_cmpint(recv(fd, received, sizeof(received), MSG_WAITALL), ==,
                    sizeof(received));
    g_assert_cmpuint(ldl_be_p(received), ==, 60);
    g_assert_cmpmem(received + 4, 60, frame, 60);
    close(fd);
    qtest_end();
}
#endif

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/airoha/watchdog/rebase", test_watchdog_rebase);
    qtest_add_func("/airoha/i2c/disabled", test_i2c_disabled);
    qtest_add_func("/airoha/i2c/readonly", test_i2c_readonly);
    qtest_add_func("/airoha/i2c/reset-lines", test_i2c_reset_lines);
    qtest_add_func("/airoha/i2c/interrupt", test_i2c_interrupt_status);
    qtest_add_func("/airoha/qdma/disabled", test_qdma_disabled);
    qtest_add_func("/airoha/qdma/ownership", test_qdma_ownership);
    qtest_add_func("/airoha/qdma/irq-selection", test_qdma_irq_selection);
    qtest_add_func("/airoha/qdma/irq-full", test_qdma_irq_full);
    qtest_add_func("/airoha/qdma/completion-error", test_qdma_completion_error);
    qtest_add_func("/airoha/qdma/sentinel", test_qdma_sentinel);
    qtest_add_func("/airoha/snfi/read-clear", test_snfi_read_clear);
    qtest_add_func("/airoha/snfi/feature-address", test_snfi_feature_address);
    qtest_add_func("/airoha/snfi/byte-lanes", test_snfi_byte_lanes);
    qtest_add_func("/airoha/qdma/pending-timer", test_qdma_pending_timer);
    qtest_add_func("/airoha/msdc/reset", test_msdc_reset_values);
    qtest_add_func("/airoha/msdc/byte-enable", test_msdc_byte_enable);
    qtest_add_func("/airoha/reset-values", test_device_reset_values);
    qtest_add_func("/airoha/msdc/basic-dma", test_msdc_basic_dma);
    qtest_add_func("/airoha/msdc/bad-dma", test_msdc_bad_dma);
    qtest_add_func("/airoha/msdc/short-chain", test_msdc_short_chain);
    qtest_add_func("/airoha/msdc/descriptor", test_msdc_descriptor);
    qtest_add_func("/airoha/msdc/gpd-checksum", test_msdc_gpd_checksum);
    qtest_add_func("/airoha/msdc/bd-checksum", test_msdc_bd_checksum);
    qtest_add_func("/airoha/msdc/ownership", test_msdc_ownership);
    qtest_add_func("/airoha/watchdog/clock-change", test_watchdog_clock_change);
    qtest_add_func("/airoha/i2c/reset-held", test_i2c_reset_held);
    qtest_add_func("/airoha/i2c/repeated-start", test_i2c_repeated_start);
    qtest_add_func("/airoha/nand/readonly", test_nand_readonly);
    qtest_add_func("/airoha/pcie/reset", test_pcie_reset_values);
    qtest_add_func("/airoha/migration-blocked", test_migration_blocked);
    qtest_add_func("/airoha/reset-byte-lanes", test_reset_byte_lanes);
    qtest_add_func("/airoha/msdc/top-reset-held", test_msdc_top_reset_held);
#ifndef _WIN32
    qtest_add_func("/airoha/qdma/rx-offset", test_qdma_rx_offset);
    qtest_add_func("/airoha/gsw/mib-control", test_gsw_mib_control);
    qtest_add_func("/airoha/qdma/scatter-backpressure",
                   test_qdma_scatter_backpressure);
#endif
    return g_test_run();
}
