/*
 * Airoha AN7581 / EN7581 SoC emulation
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_AIROHA_AN7581_H
#define HW_ARM_AIROHA_AN7581_H

#include "target/arm/cpu.h"
#include "hw/intc/arm_gicv3_common.h"
#include "hw/arm/airoha-pcie.h"
#include "hw/i2c/airoha-i2c.h"
#include "hw/misc/airoha-syscon.h"
#include "hw/net/airoha-eth.h"
#include "hw/net/airoha-gsw.h"
#include "hw/net/airoha-pcs.h"
#include "hw/net/as21xxx-phy.h"
#include "hw/sd/airoha-msdc.h"
#include "hw/ssi/airoha-snfi.h"
#include "hw/watchdog/airoha-wdt.h"
#include "hw/core/sysbus.h"
#include "qom/object.h"
#include "qemu/units.h"

struct SerialMM;

#define TYPE_AIROHA_AN7581 "airoha-an7581-soc"
OBJECT_DECLARE_SIMPLE_TYPE(AirohaAn7581State, AIROHA_AN7581)

#define AIROHA_AN7581_NUM_CPUS      4
/* Hardware reports 256 SPIs (the current OpenWrt dtsi uses up to SPI 170). */
#define AIROHA_AN7581_NUM_IRQS      256
#define AIROHA_AN7581_RAM_START     0x80000000ULL
#define AIROHA_AN7581_RAM_SIZE_MAX  (8 * GiB)
/* Reserved for ATF/BL31 on real hardware. */
#define AIROHA_AN7581_ATF_SIZE      (2 * MiB)
#define AIROHA_AN7581_SYS_CNT_FRQ   25000000ULL

#define AIROHA_AN7581_GICD_BASE     0x09000000ULL
#define AIROHA_AN7581_GICR_BASE     0x09080000ULL
#define AIROHA_AN7581_UART1_BASE    0x1fbf0000ULL
#define AIROHA_AN7581_UART1_SPI     18
#define AIROHA_AN7581_NUM_PCIE      3
#define AIROHA_AN7581_NUM_I2C       2

struct AirohaAn7581State {
    SysBusDevice parent_obj;

    ARMCPU cpu[AIROHA_AN7581_NUM_CPUS];
    GICv3State gic;
    AirohaSysconState scu;
    AirohaSysconState chip_scu;
    AirohaSysconState pbus_csr;
    AirohaSysconState sysctrl;
    AirohaWdtState watchdog;
    AirohaEthState eth;
    AirohaGswState gsw;
    AirohaPcsState pcs;
    As21xxxPhyState as21phy;
    AirohaPciePhyState pcie_phy;
    AirohaPcieState pcie[AIROHA_AN7581_NUM_PCIE];
    AirohaSnfiState snfi;
    AirohaMsdcState msdc;
    AirohaI2cState i2c[AIROHA_AN7581_NUM_I2C];
    struct SerialMM *uart1;
};

#endif /* HW_ARM_AIROHA_AN7581_H */
