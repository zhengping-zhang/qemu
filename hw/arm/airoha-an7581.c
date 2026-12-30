/*
 * Airoha AN7581 / EN7581 machine emulation
 *
 * Minimal M0 support: 4x Cortex-A53, GICv3, ARM generic timer,
 * RAM at 0x80000000, UART1 (ns16550) and QEMU-emulated PSCI via SMC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "system/address-spaces.h"
#include "system/system.h"
#include "hw/arm/airoha-an7581.h"
#include "hw/arm/bsa.h"
#include "hw/arm/boot.h"
#include "hw/char/serial-mm.h"
#include "hw/core/boards.h"
#include "hw/core/cpu.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/i2c/i2c.h"
#include "hw/misc/unimp.h"
#include "hw/net/mt7992_wifi.h"
#include "hw/nvram/eeprom_at24c.h"
#include "hw/sd/sd.h"
#include "hw/ssi/spi-nand.h"
#include "net/net.h"
#include "migration/vmstate.h"
#include "system/blockdev.h"
#include "qapi/error.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qobject/qlist.h"
#include "qom/object.h"
#include <libfdt.h>

#define TYPE_AIROHA_AN7581_MACHINE MACHINE_TYPE_NAME("airoha-an7581")
OBJECT_DECLARE_SIMPLE_TYPE(AirohaAn7581MachineState, AIROHA_AN7581_MACHINE)

struct AirohaAn7581MachineState {
    MachineState parent_obj;

    AirohaAn7581State soc;
    struct arm_boot_info boot_info;
    bool i2c_eeprom;
    bool has_emmc;
};

static const struct {
    hwaddr base;
    hwaddr size;
    const char *name;
} airoha_an7581_unimplemented[] = {
    { 0x09040000, 0x2000, "airoha.gicc" },
    { 0x09050000, 0x2000, "airoha.gich" },
    { 0x09060000, 0x20000, "airoha.gicv" },
    { 0x1e900000, 0x313000, "airoha.npu" },
    { 0x1efbd000, 0xd5c, "airoha.thermal" },
    { 0x1faa1000, 0xc04, "airoha.trng" },
    { 0x1fab0000, 0x3e00, "airoha.usb0" },
    { 0x1fad0000, 0x3e00, "airoha.usb1" },
    { 0x1fb70000, 0x1000, "airoha.crypto" },
};

static void airoha_an7581_init(Object *obj)
{
    AirohaAn7581State *s = AIROHA_AN7581(obj);

    object_initialize_child(obj, "gic", &s->gic, gicv3_class_name());
    object_initialize_child(obj, "scu", &s->scu, TYPE_AIROHA_SYSCON);
    object_initialize_child(obj, "chip-scu", &s->chip_scu, TYPE_AIROHA_SYSCON);
    object_initialize_child(obj, "pbus-csr", &s->pbus_csr, TYPE_AIROHA_SYSCON);
    object_initialize_child(obj, "sysctrl", &s->sysctrl, TYPE_AIROHA_SYSCON);
    object_initialize_child(obj, "watchdog", &s->watchdog, TYPE_AIROHA_WDT);
    object_initialize_child(obj, "eth", &s->eth, TYPE_AIROHA_ETH);
    object_initialize_child(obj, "gsw", &s->gsw, TYPE_AIROHA_GSW);
    object_initialize_child(obj, "pcs", &s->pcs, TYPE_AIROHA_PCS);
    object_initialize_child(obj, "as21phy", &s->as21phy, TYPE_AS21XXX_PHY);
    object_initialize_child(obj, "snfi", &s->snfi, TYPE_AIROHA_SNFI);
    object_initialize_child(obj, "msdc", &s->msdc, TYPE_AIROHA_MSDC);
    for (size_t i = 0; i < AIROHA_AN7581_NUM_I2C; i++) {
        char name[16];

        snprintf(name, sizeof(name), "i2c%zu", i);
        object_initialize_child(obj, name, &s->i2c[i], TYPE_AIROHA_I2C);
    }
    object_initialize_child(obj, "pcie-phy", &s->pcie_phy,
                            TYPE_AIROHA_PCIE_PHY);
    for (size_t i = 0; i < AIROHA_AN7581_NUM_PCIE; i++) {
        char name[16];

        snprintf(name, sizeof(name), "pcie%zu", i);
        object_initialize_child(obj, name, &s->pcie[i], TYPE_AIROHA_PCIE);
    }

    s->scu.sysctrl = &s->sysctrl;
    s->scu.watchdog = &s->watchdog;
    s->watchdog.scu = &s->scu;
    s->watchdog.chip_scu = &s->chip_scu;
    s->chip_scu.watchdog = &s->watchdog;

    s->eth.gsw = &s->gsw;
    s->gsw.eth = &s->eth;
    s->gsw.as21phy = &s->as21phy;
    s->pcs.eth = &s->eth;
    s->as21phy.eth = &s->eth;
    s->scu.eth = &s->eth;
    s->scu.gsw = &s->gsw;
    s->scu.snfi = &s->snfi;
    s->scu.msdc = &s->msdc;
    for (size_t i = 0; i < AIROHA_AN7581_NUM_I2C; i++) {
        s->scu.i2c[i] = &s->i2c[i];
    }
    for (size_t i = 0; i < AIROHA_AN7581_NUM_PCIE; i++) {
        s->pcie[i].phy = &s->pcie_phy;
    }
}

static void airoha_an7581_realize(DeviceState *dev, Error **errp)
{
    AirohaAn7581State *s = AIROHA_AN7581(dev);
    MachineState *ms = MACHINE(qdev_get_machine());
    DeviceState *gicdev = DEVICE(&s->gic);
    SysBusDevice *gicsbd = SYS_BUS_DEVICE(&s->gic);
    const char *cpu_type = ms->cpu_type ?: ARM_CPU_TYPE_NAME("cortex-a53");
    QList *redist_region_count;
    int i;

    if (ms->smp.cpus > AIROHA_AN7581_NUM_CPUS) {
        error_setg(errp, "%s: Only %d CPUs are supported (%d requested)",
                   TYPE_AIROHA_AN7581, AIROHA_AN7581_NUM_CPUS, ms->smp.cpus);
        return;
    }

    for (i = 0; i < ms->smp.cpus; i++) {
        g_autofree char *name = g_strdup_printf("cpu%d", i);

        object_initialize_child(OBJECT(dev), name, &s->cpu[i], cpu_type);
    }

    /* CPUs */
    for (i = 0; i < ms->smp.cpus; i++) {
        if (ms->smp.cpus > 1 &&
            object_property_find(OBJECT(&s->cpu[i]), "reset-cbar")) {
            object_property_set_int(OBJECT(&s->cpu[i]), "reset-cbar",
                                    AIROHA_AN7581_GICD_BASE, &error_abort);
        }

        object_property_set_int(OBJECT(&s->cpu[i]), "cntfrq",
                                AIROHA_AN7581_SYS_CNT_FRQ, &error_abort);

        /*
         * The real platform enters Linux at EL2 (non-secure) with PSCI
         * provided by ATF.  Emulate that exception level with QEMU's PSCI
         * via SMC (the an7581.dtsi psci method is "smc"); keep EL3 off
         * because we skip ATF for now.
         */
        if (object_property_find(OBJECT(&s->cpu[i]), "has_el2")) {
            object_property_set_bool(OBJECT(&s->cpu[i]), "has_el2",
                                     true, &error_abort);
        }
        if (object_property_find(OBJECT(&s->cpu[i]), "has_el3")) {
            object_property_set_bool(OBJECT(&s->cpu[i]), "has_el3",
                                     false, &error_abort);
        }

        if (i) {
            object_property_set_bool(OBJECT(&s->cpu[i]), "start-powered-off",
                                     true, &error_abort);
        }

        if (!qdev_realize(DEVICE(&s->cpu[i]), NULL, errp)) {
            return;
        }
    }

    /* GICv3 */
    qdev_prop_set_uint32(gicdev, "num-cpu", ms->smp.cpus);
    qdev_prop_set_uint32(gicdev, "num-irq",
                         AIROHA_AN7581_NUM_IRQS + GIC_INTERNAL);
    redist_region_count = qlist_new();
    qlist_append_int(redist_region_count, ms->smp.cpus);
    qdev_prop_set_array(gicdev, "redist-region-count", redist_region_count);
    object_property_set_link(OBJECT(&s->gic), "sysmem",
                             OBJECT(get_system_memory()), &error_fatal);
    if (!sysbus_realize(gicsbd, errp)) {
        return;
    }
    sysbus_mmio_map(gicsbd, 0, AIROHA_AN7581_GICD_BASE);
    sysbus_mmio_map(gicsbd, 1, AIROHA_AN7581_GICR_BASE);

    /*
     * Wire the generic timer, GICv3 maintenance and PMU interrupts from
     * each CPU to the GIC PPIs, and the GIC outputs to the CPUs.
     */
    for (i = 0; i < ms->smp.cpus; i++) {
        DeviceState *cpudev = DEVICE(&s->cpu[i]);
        int intidbase = AIROHA_AN7581_NUM_IRQS + i * GIC_INTERNAL;
        qemu_irq irq;
        static const int timer_irqs[] = {
            [GTIMER_PHYS] = ARCH_TIMER_NS_EL1_IRQ,
            [GTIMER_VIRT] = ARCH_TIMER_VIRT_IRQ,
            [GTIMER_HYP]  = ARCH_TIMER_NS_EL2_IRQ,
            [GTIMER_SEC]  = ARCH_TIMER_S_EL1_IRQ,
        };

        for (int j = 0; j < ARRAY_SIZE(timer_irqs); j++) {
            irq = qdev_get_gpio_in(gicdev, intidbase + timer_irqs[j]);
            qdev_connect_gpio_out(cpudev, j, irq);
        }

        irq = qdev_get_gpio_in(gicdev, intidbase + ARCH_GIC_MAINT_IRQ);
        qdev_connect_gpio_out_named(cpudev, "gicv3-maintenance-interrupt",
                                    0, irq);

        irq = qdev_get_gpio_in(gicdev, intidbase + VIRTUAL_PMU_IRQ);
        qdev_connect_gpio_out_named(cpudev, "pmu-interrupt", 0, irq);

        sysbus_connect_irq(gicsbd, i,
                           qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
        sysbus_connect_irq(gicsbd, i + ms->smp.cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));
        sysbus_connect_irq(gicsbd, i + 2 * ms->smp.cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_VIRQ));
        sysbus_connect_irq(gicsbd, i + 3 * ms->smp.cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_VFIQ));
    }

    /*
     * M1 system control blocks: SCU (clock gate/reset), chip SCU
     * (clock dividers + pinctrl mux/conf), pbus CSR, system-controller
     * (GPIO/pinctrl/pwm register block) and the watchdog timer.
     */
    {
        struct {
            AirohaSysconState *sc;
            uint32_t variant;
            uint32_t size;
            hwaddr addr;
        } syscons[] = {
            { &s->scu, AIROHA_SYSCON_SCU, 0x970, 0x1fb00000 },
            { &s->chip_scu, AIROHA_SYSCON_CHIP_SCU, 0x388, 0x1fa20000 },
            { &s->pbus_csr, AIROHA_SYSCON_PBUS_CSR, 0x100, 0x1fbe3400 },
            { &s->sysctrl, AIROHA_SYSCON_SYSCTRL, 0xc0, 0x1fbf0200 },
        };

        for (size_t j = 0; j < ARRAY_SIZE(syscons); j++) {
            qdev_prop_set_uint32(DEVICE(syscons[j].sc), "variant",
                                 syscons[j].variant);
            qdev_prop_set_uint32(DEVICE(syscons[j].sc), "size",
                                 syscons[j].size);
            if (!sysbus_realize(SYS_BUS_DEVICE(syscons[j].sc), errp)) {
                return;
            }
            sysbus_mmio_map(SYS_BUS_DEVICE(syscons[j].sc), 0,
                            syscons[j].addr);
        }
    }

    if (!sysbus_realize(SYS_BUS_DEVICE(&s->watchdog), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->watchdog), 0, 0x1fbf0100);
    /* Timer3/watchdog interrupt is GIC_SPI 25 (level-high). */
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->watchdog), 0,
                       qdev_get_gpio_in(gicdev, 25));

    /* SNFI: SPI/SNAND FIFO block at 0x1fa10000, NFI block at 0x1fa11000 */
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->snfi), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->snfi), 0, 0x1fa10000);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->snfi), 1, 0x1fa11000);

    /* MSDC0: 0x1fa0e000, GIC SPI 170, mt7622-compatible register layout */
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->msdc), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->msdc), 0, 0x1fa0e000);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->msdc), 1, 0x1fa0c000);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->msdc), 0,
                       qdev_get_gpio_in(gicdev, 170));

    /* I2C0/I2C1: MT7621-style SM0 controller at 0x1fbf8000/0x1fbf8100 */
    {
        static const hwaddr i2c_bases[AIROHA_AN7581_NUM_I2C] = {
            0x1fbf8000, 0x1fbf8100,
        };

        for (size_t j = 0; j < AIROHA_AN7581_NUM_I2C; j++) {
            if (!sysbus_realize(SYS_BUS_DEVICE(&s->i2c[j]), errp)) {
                return;
            }
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->i2c[j]), 0, i2c_bases[j]);
        }
    }

    /*
     * Frame engine + QDMA0/1 + GDM1/GDM4 conduits.  The WAN backend is
     * attached with -nic ...,model=wan0.
     */
    qemu_configure_nic_device(DEVICE(&s->eth), false, "wan0");
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->eth), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->eth), 0, 0x1fb50000);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->eth), 1, 0x1fb54000);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->eth), 2, 0x1fb56000);
    {
        static const int eth_spis[AIROHA_ETH_NUM_IRQS] = {
            37, 55, 56, 57, 38, 58, 59, 60, 49, 64,
        };
        for (size_t j = 0; j < ARRAY_SIZE(eth_spis); j++) {
            sysbus_connect_irq(SYS_BUS_DEVICE(&s->eth), j,
                               qdev_get_gpio_in(gicdev, eth_spis[j]));
        }
    }

    /* Ethernet PCS/SerDes (0x1fa09000 + 0x1fa70000..0x1fa7bfff). */
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->pcs), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->pcs), 0, 0x1fa09000);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->pcs), 1, 0x1fa70000);

    /* External AS21xxx/8831 PHY behind the switch's indirect MDIO. */
    if (!qdev_realize(DEVICE(&s->as21phy), NULL, errp)) {
        return;
    }

    /* Integrated Ethernet switch (GSW) */
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->gsw), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->gsw), 0, 0x1fb58000);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->gsw), 0,
                       qdev_get_gpio_in(gicdev, 31));

    /*
     * PCIe PHY and three MediaTek/Airoha Gen3 PCIe host controllers.
     * The PHY register windows are mapped so the stock phy-airoha-pcie
     * driver's init sequence succeeds; the host is wired to SPI 39..41.
     */
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->pcie_phy), errp)) {
        return;
    }
    {
        static const hwaddr phy_addrs[AIROHA_PCIE_PHY_NUM_BLOCKS] = {
            [AIROHA_PCIE_PHY_CSR2L]   = 0x1fa5a000,
            [AIROHA_PCIE_PHY_PMA0]    = 0x1fa5b000,
            [AIROHA_PCIE_PHY_PMA1]    = 0x1fa5c000,
            [AIROHA_PCIE_PHY_P0_DTIME] = 0x1fc10000,
            [AIROHA_PCIE_PHY_P1_DTIME] = 0x1fc30000,
            [AIROHA_PCIE_PHY_RX_AEQ]  = 0x1fc15000,
        };
        for (size_t j = 0; j < AIROHA_PCIE_PHY_NUM_BLOCKS; j++) {
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->pcie_phy), j, phy_addrs[j]);
        }
    }
    {
        static const hwaddr pcie_bases[AIROHA_AN7581_NUM_PCIE] = {
            0x1fc00000, 0x1fc20000, 0x1fc40000,
        };
        static const hwaddr pcie_mem_bases[AIROHA_AN7581_NUM_PCIE] = {
            0x20000000, 0x24000000, 0x28000000,
        };
        static const int pcie_spis[AIROHA_AN7581_NUM_PCIE] = {
            39, 40, 41,
        };
        static const char *const pcie_paths[AIROHA_AN7581_NUM_PCIE] = {
            "0000:00", "0001:00", "0002:00",
        };
        static const char *const pcie_cards[AIROHA_AN7581_NUM_PCIE] = {
            TYPE_MT7992_WIFI, TYPE_MT7992_WIFI, NULL,
        };

        for (size_t j = 0; j < AIROHA_AN7581_NUM_PCIE; j++) {
            DeviceState *pdev = DEVICE(&s->pcie[j]);

            qdev_prop_set_uint64(pdev, "mem-base", pcie_mem_bases[j]);
            qdev_prop_set_uint64(pdev, "mem-size", 0x4000000);
            qdev_prop_set_string(pdev, "bus-path", pcie_paths[j]);
            if (pcie_cards[j]) {
                qdev_prop_set_string(pdev, "card", pcie_cards[j]);
            }
            qdev_prop_set_uint8(pdev, "chassis", j + 1);
            if (!sysbus_realize(SYS_BUS_DEVICE(pdev), errp)) {
                return;
            }
            sysbus_mmio_map(SYS_BUS_DEVICE(pdev), 0, pcie_bases[j]);
            sysbus_connect_irq(SYS_BUS_DEVICE(pdev), 0,
                               qdev_get_gpio_in(gicdev, pcie_spis[j]));
        }
    }

    /* UART1: ns16550, 32-bit registers spaced 4 bytes, GIC SPI 18 */
    s->uart1 = serial_mm_init(get_system_memory(), AIROHA_AN7581_UART1_BASE, 2,
                              qdev_get_gpio_in(gicdev,
                                               AIROHA_AN7581_UART1_SPI),
                              115200, serial_hd(0), DEVICE_LITTLE_ENDIAN);
    s->scu.uart = s->uart1;

    /* Map the remaining known MMIO blocks as unimplemented for diagnostics. */
    for (size_t j = 0; j < ARRAY_SIZE(airoha_an7581_unimplemented); j++) {
        create_unimplemented_device(airoha_an7581_unimplemented[j].name,
                                    airoha_an7581_unimplemented[j].base,
                                    airoha_an7581_unimplemented[j].size);
    }
}

static const VMStateDescription vmstate_airoha_an7581 = {
    .name = "airoha-an7581",
    .unmigratable = true,
};

static void airoha_an7581_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = airoha_an7581_realize;
    dc->desc = "Airoha AN7581 SoC";
    dc->vmsd = &vmstate_airoha_an7581;
}

static void airoha_nop_nodes_by_compatible(void *fdt, const char *compatible)
{
    int offset = fdt_node_offset_by_compatible(fdt, -1, compatible);

    while (offset >= 0) {
        fdt_nop_node(fdt, offset);
        offset = fdt_node_offset_by_compatible(fdt, offset, compatible);
    }
}

static void airoha_nop_node_by_path(void *fdt, const char *path)
{
    int offset = fdt_path_offset(fdt, path);

    if (offset >= 0) {
        fdt_nop_node(fdt, offset);
    }
}

static void airoha_set_reserved_mem_reg(void *fdt, int node,
                                        uint64_t base, uint64_t size)
{
    uint32_t reg[4] = {
        cpu_to_be32(base >> 32), cpu_to_be32(base & 0xffffffff),
        cpu_to_be32(size >> 32), cpu_to_be32(size & 0xffffffff),
    };

    if (fdt_setprop(fdt, node, "reg", reg, sizeof(reg)) < 0) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-an7581: failed to relocate reserved-memory\n");
    }
}

static void airoha_prune_reserved_memory(void *fdt, uint64_t ram_end)
{
    GArray *to_nop = g_array_new(FALSE, FALSE, sizeof(int));
    int offset = fdt_path_offset(fdt, "/reserved-memory");
    int child;
    int qdma0 = -1, qdma1 = -1;
    uint64_t qdma0_size = 0, qdma1_size = 0;

    if (offset < 0) {
        g_array_free(to_nop, TRUE);
        return;
    }

    /*
     * Preserve the QDMA forwarding buffers referenced by the frame engine
     * memory-region properties; the remaining reserved regions belong to
     * unmodelled NPU/OP-TEE/ATF components.
     *
     * The stock addresses overlap the region where QEMU places the DTB
     * (loader_start + 128 MiB).  Move the buffers to the top of RAM so the
     * kernel can reserve them without colliding with the DTB.
     */
    for (child = fdt_first_subnode(fdt, offset); child >= 0;
         child = fdt_next_subnode(fdt, child)) {
        const char *name = fdt_get_name(fdt, child, NULL);
        const uint8_t *reg;
        int len;
        uint64_t size = 0;

        if (!name) {
            continue;
        }
        if (!g_str_has_prefix(name, "qdma0-buf") &&
            !g_str_has_prefix(name, "qdma1-buf")) {
            g_array_append_val(to_nop, child);
            continue;
        }
        reg = fdt_getprop(fdt, child, "reg", &len);
        if (reg && len >= 16) {
            size = ((uint64_t)ldl_be_p(reg + 8) << 32) |
                   ldl_be_p(reg + 12);
        }
        if (g_str_has_prefix(name, "qdma0-buf")) {
            qdma0 = child;
            qdma0_size = size;
        } else {
            qdma1 = child;
            qdma1_size = size;
        }
    }
    if (qdma0 >= 0 && qdma1 >= 0 && qdma0_size && qdma1_size &&
        ram_end > AIROHA_AN7581_RAM_START &&
        qdma0_size + qdma1_size < ram_end - AIROHA_AN7581_RAM_START) {
        uint64_t qdma1_base = ram_end - qdma1_size;
        uint64_t qdma0_base = qdma1_base - qdma0_size;

        airoha_set_reserved_mem_reg(fdt, qdma0, qdma0_base, qdma0_size);
        airoha_set_reserved_mem_reg(fdt, qdma1, qdma1_base, qdma1_size);
    }
    for (guint i = 0; i < to_nop->len; i++) {
        fdt_nop_node(fdt, g_array_index(to_nop, int, i));
    }
    g_array_free(to_nop, TRUE);
}

static void airoha_set_okay_by_path(void *fdt, const char *path)
{
    int offset = fdt_path_offset(fdt, path);

    if (offset >= 0 && fdt_setprop_string(fdt, offset, "status", "okay") < 0) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "airoha-an7581: failed to enable %s\n", path);
    }
}

static void airoha_set_okay_by_compatible(void *fdt, const char *compatible)
{
    int offset = fdt_node_offset_by_compatible(fdt, -1, compatible);

    while (offset >= 0) {
        if (fdt_setprop_string(fdt, offset, "status", "okay") < 0) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "airoha-an7581: failed to enable %s\n", compatible);
        }
        offset = fdt_node_offset_by_compatible(fdt, offset, compatible);
    }
}

static void airoha_enable_gdm4(void *fdt)
{
    int offset = fdt_node_offset_by_compatible(fdt, -1, "airoha,eth-mac");

    while (offset >= 0) {
        int len;
        const uint8_t *reg = fdt_getprop(fdt, offset, "reg", &len);

        if (reg && len >= sizeof(uint32_t) &&
            ldl_be_p(reg) == 4 &&
            fdt_getprop(fdt, offset, "phy-mode", NULL) &&
            fdt_setprop_string(fdt, offset, "status", "okay") < 0) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "airoha-an7581: failed to enable gdm4\n");
        }
        offset = fdt_node_offset_by_compatible(fdt, offset,
                                               "airoha,eth-mac");
    }
}

/*
 * Reduce the stock OpenWrt AN7581 DTB to the hardware modelled by M0.
 * Everything not implemented yet is nop'ed out so Linux does not probe
 * missing hardware; this will be relaxed as more devices are modelled.
 */
static void airoha_an7581_modify_dtb(const struct arm_boot_info *info,
                                     void *fdt)
{
    static const char * const unmodelled_compat[] = {
        "operating-points-v2",
        "gpio-keys-polled",
        "pwm-leds",
        "gpio-leds",
        "airoha,en7581-pwm",
        "airoha,an7581-wm8960-sound",
        "wlf,wm8960",
    };
    static const char * const kept_soc_compat[] = {
        "arm,gic-v3",
        "ns16550",
        "airoha,en7581-scu",
        "airoha,en7581-chip-scu",
        "airoha,en7581-pbus-csr",
        "simple-mfd", /* system-controller: pinctrl/gpio/pwm parent */
        "airoha,en7581-wdt",
        "airoha,en7581-eth",
        "airoha,en7581-switch",
        "airoha,an7581-pcs-eth",
        "airoha,an7581-pcs-pon",
        "airoha,en7581-pcie",
        "airoha,en7581-pcie-phy",
        "airoha,en7581-snand",
        "airoha,an7581-i2c",
        "fixed-clock", /* i2cclock inside /soc */
        "mediatek,mt7622-mmc",
    };
    static const char * const cpu_props_to_nop[] = {
        "operating-points-v2",
        "clocks",
        "clock-names",
        "power-domains",
        "power-domain-names",
        "cpu-idle-states",
    };
    AirohaAn7581MachineState *ms =
        container_of(info, AirohaAn7581MachineState, boot_info);
    uint64_t usable_start = AIROHA_AN7581_RAM_START + AIROHA_AN7581_ATF_SIZE;
    uint64_t usable_size = info->ram_size > AIROHA_AN7581_ATF_SIZE ?
                           info->ram_size - AIROHA_AN7581_ATF_SIZE : 0;
    uint32_t usable_cells[4];
    int soc, chosen, cpu;
    GArray *to_nop;

    for (size_t i = 0; i < ARRAY_SIZE(unmodelled_compat); i++) {
        airoha_nop_nodes_by_compatible(fdt, unmodelled_compat[i]);
    }

    airoha_nop_node_by_path(fdt, "/cpufreq");
    airoha_nop_node_by_path(fdt, "/thermal-zones");
    airoha_prune_reserved_memory(fdt,
                                 AIROHA_AN7581_RAM_START + info->ram_size);
    airoha_nop_node_by_path(fdt, "/sound");

    /*
     * Keep the modelled devices in /soc (GIC, UART1, SCU/chip SCU/pbus
     * syscons, system-controller/pinctrl, watchdog, SNFI, MSDC and I2C).
     * Collect offsets first because nop'ing a node changes the tree layout.
     */
    soc = fdt_path_offset(fdt, "/soc");
    if (soc >= 0) {
        int child;

        to_nop = g_array_new(FALSE, FALSE, sizeof(int));
        for (child = fdt_first_subnode(fdt, soc); child >= 0;
             child = fdt_next_subnode(fdt, child)) {
            bool keep = false;

            for (size_t j = 0; j < ARRAY_SIZE(kept_soc_compat); j++) {
                if (fdt_node_check_compatible(fdt, child,
                                              kept_soc_compat[j]) == 0) {
                    keep = true;
                    break;
                }
            }
            if (keep) {
                continue;
            }
            g_array_append_val(to_nop, child);
        }
        for (guint i = 0; i < to_nop->len; i++) {
            fdt_nop_node(fdt, g_array_index(to_nop, int, i));
        }
        g_array_free(to_nop, TRUE);
    }

    /*
     * The base multi-EVB DTS keeps these nodes disabled.  QEMU always has
     * the SNFI controller/SPI-NAND flash and i2c0 (i2c1 remains disabled
     * unless a custom DTB enables it); the eMMC node is enabled only when
     * an IF_SD image is attached.
     */
    airoha_set_okay_by_compatible(fdt, "airoha,en7581-snand");
    airoha_set_okay_by_path(fdt, "/soc/i2c0@1fbf8000");
    airoha_enable_gdm4(fdt);
    if (ms->has_emmc) {
        airoha_set_okay_by_compatible(fdt, "mediatek,mt7622-mmc");
    }

    /* Remove references to the clock/power-domain/OPP providers removed above. */
    cpu = fdt_node_offset_by_compatible(fdt, -1, "arm,cortex-a53");
    while (cpu >= 0) {
        for (size_t i = 0; i < ARRAY_SIZE(cpu_props_to_nop); i++) {
            fdt_nop_property(fdt, cpu, cpu_props_to_nop[i]);
        }
        cpu = fdt_node_offset_by_compatible(fdt, cpu, "arm,cortex-a53");
    }

    /* Keep usable memory range consistent with the RAM size passed via -m. */
    /*
     * The watchdog block's hardware window is 0x100 bytes, but the stock
     * OpenWrt DTS describes only 0x38 while the driver accesses offset
     * 0x38 (RLDWDOG).  Widen the reg property for the QEMU guest.
     */
    cpu = fdt_node_offset_by_compatible(fdt, -1, "airoha,en7581-wdt");
    if (cpu >= 0) {
        uint32_t reg[4] = {
            cpu_to_be32(0),
            cpu_to_be32(0x1fbf0100),
            cpu_to_be32(0),
            cpu_to_be32(0x100),
        };
        uint32_t irq[3] = {
            cpu_to_be32(0),  /* GIC_SPI */
            cpu_to_be32(25),
            cpu_to_be32(4),  /* IRQ_TYPE_LEVEL_HIGH */
        };

        fdt_setprop(fdt, cpu, "reg", reg, sizeof(reg));
        fdt_setprop(fdt, cpu, "interrupts", irq, sizeof(irq));
    }

    /*
     * Keep the QDMA reserved-memory references so the frame engine driver
     * uses the reserved forwarding buffers instead of falling back to a
     * large contiguous dmam_alloc_coherent() allocation (the prplOS 6.6
     * driver requests 32 MiB, above MAX_ORDER on the 512 MiB guest).
     * Only the NPU reference goes away because the NPU node is removed.
     */
    soc = fdt_node_offset_by_compatible(fdt, -1, "airoha,en7581-eth");
    if (soc >= 0) {
        if (fdt_nop_property(fdt, soc, "airoha,npu") < 0) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "airoha-an7581: failed to nop eth prop %s\n",
                          "airoha,npu");
        }
    }

    chosen = fdt_path_offset(fdt, "/chosen");
    if (chosen >= 0) {
        usable_cells[0] = cpu_to_be32(usable_start >> 32);
        usable_cells[1] = cpu_to_be32(usable_start & 0xffffffff);
        usable_cells[2] = cpu_to_be32(usable_size >> 32);
        usable_cells[3] = cpu_to_be32(usable_size & 0xffffffff);
        if (fdt_setprop(fdt, chosen, "linux,usable-memory-range",
                        usable_cells, sizeof(usable_cells)) < 0) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "airoha-an7581: failed to update usable-memory-range\n");
        }
    }
}

static bool airoha_machine_get_i2c_eeprom(Object *obj, Error **errp)
{
    return AIROHA_AN7581_MACHINE(obj)->i2c_eeprom;
}

static void airoha_machine_set_i2c_eeprom(Object *obj, bool value,
                                          Error **errp)
{
    AIROHA_AN7581_MACHINE(obj)->i2c_eeprom = value;
}

static void airoha_an7581_machine_init(MachineState *machine)
{
    AirohaAn7581MachineState *s = AIROHA_AN7581_MACHINE(machine);
    DriveInfo *nand_di = drive_get(IF_MTD, 0, 0);
    DriveInfo *emmc_di = drive_get(IF_SD, 0, 0);
    DeviceState *nand, *card;

    if (machine->ram_size <= AIROHA_AN7581_ATF_SIZE) {
        error_report("RAM size must be larger than the 2MiB ATF reserved area");
        exit(1);
    }
    if (machine->ram_size > AIROHA_AN7581_RAM_SIZE_MAX) {
        error_report("RAM size " RAM_ADDR_FMT " above max supported (%08" PRIx64 ")",
                     machine->ram_size, AIROHA_AN7581_RAM_SIZE_MAX);
        exit(1);
    }

    s->boot_info = (struct arm_boot_info) {
        .loader_start = AIROHA_AN7581_RAM_START,
        .board_id = -1,
        .ram_size = machine->ram_size,
        .psci_conduit = QEMU_PSCI_CONDUIT_SMC,
        .modify_dtb = airoha_an7581_modify_dtb,
    };

    s->has_emmc = emmc_di != NULL;

    object_initialize_child(OBJECT(machine), "soc", &s->soc,
                            TYPE_AIROHA_AN7581);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(&s->soc), &error_fatal);

    memory_region_add_subregion(get_system_memory(), AIROHA_AN7581_RAM_START,
                                machine->ram);

    /* Attach the SPI-NAND flash to the SNFI controller. */
    nand = qdev_new(TYPE_SPI_NAND);
    if (nand_di) {
        qdev_prop_set_drive_err(nand, "drive",
                                blk_by_legacy_dinfo(nand_di), &error_fatal);
    }
    qdev_realize_and_unref(nand,
                           qdev_get_child_bus(DEVICE(&s->soc.snfi), "spi"),
                           &error_fatal);
    qdev_connect_gpio_out_named(DEVICE(&s->soc.snfi), "cs", 0,
                                qdev_get_gpio_in_named(nand, SSI_GPIO_CS, 0));

    /*
     * Attach an eMMC card when -drive if=sd is given.  The raw image is
     * laid out as boot0 + boot1 (4 MiB each) followed by the user area,
     * matching the AN7581 eMMC images used by the router-emulator target.
     */
    if (emmc_di) {
        card = qdev_new(TYPE_EMMC);
        qdev_prop_set_uint64(card, "boot-partition-size", 4 * MiB);
        qdev_prop_set_uint8(card, "boot-config", 1 << 3);
        qdev_prop_set_drive_err(card, "drive",
                                blk_by_legacy_dinfo(emmc_di), &error_fatal);
        qdev_realize_and_unref(card,
                               qdev_get_child_bus(DEVICE(&s->soc.msdc),
                                                  "sd-bus"),
                               &error_fatal);
    }

    if (s->i2c_eeprom) {
        at24c_eeprom_init(s->soc.i2c[0].bus, 0x50, 256);
    }

    arm_load_kernel(&s->soc.cpu[0], machine, &s->boot_info);
}

static void airoha_an7581_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Airoha AN7581 Evaluation Board (M0 emulation)";
    mc->init = airoha_an7581_machine_init;
    mc->default_cpus = AIROHA_AN7581_NUM_CPUS;
    mc->min_cpus = 1;
    mc->max_cpus = AIROHA_AN7581_NUM_CPUS;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a53");
    mc->default_ram_id = "airoha-an7581.ram";
    mc->default_ram_size = 512 * MiB;

    object_class_property_add_bool(oc, "i2c-eeprom",
                                   airoha_machine_get_i2c_eeprom,
                                   airoha_machine_set_i2c_eeprom);
    object_class_property_set_description(oc, "i2c-eeprom",
        "Attach a 256-byte AT24C02 EEPROM at address 0x50 on i2c0");
}

static const TypeInfo airoha_an7581_types[] = {
    {
        .name           = TYPE_AIROHA_AN7581,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(AirohaAn7581State),
        .instance_init  = airoha_an7581_init,
        .class_init     = airoha_an7581_class_init,
    },
    {
        .name           = TYPE_AIROHA_AN7581_MACHINE,
        .parent         = TYPE_MACHINE,
        .instance_size  = sizeof(AirohaAn7581MachineState),
        .class_init     = airoha_an7581_machine_class_init,
    },
};

DEFINE_TYPES(airoha_an7581_types)
