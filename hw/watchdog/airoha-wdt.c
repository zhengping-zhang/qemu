/*
 * Airoha AN7581 / EN7581 timer/watchdog
 *
 * The block at 0x1fbf0100 is the Timer0-3 controller; Timer3 doubles as
 * the watchdog.  Register semantics follow the AN7581 Internal Programming
 * Guide (v0.2), chapter 16:
 *
 *   TIMERCTLR  @ 0x00 : RW enable bits + W1C interrupt status bits
 *                       bit25 Watchdog_Timer_Enable
 *                       bit21 Timer3_Interrupt (W1C, shared timer/watchdog)
 *                       bit5  Timer3_Enable_Disable
 *   TIMER3LVR  @ 0x2c : Timer3 load value (reset 0xffffffff)
 *   TIMER3CVR  @ 0x30 : Timer3 current value (RO, reset 0xffffffff)
 *   WDOGTHSLD  @ 0x34 : watchdog interrupt threshold (reset 0)
 *   RLDWDOG    @ 0x38 : write bit0=1 reloads the watchdog counter
 *
 * The whole Timer window is 0x1fbf0100-0x1fbf01ff in the global address
 * map; the Linux DTS only describes 0x38 bytes even though the driver
 * accesses RLDWDOG at offset 0x38, so map the full 0x100-byte window.
 *
 * Watchdog ticks at BUS clock / 2 (derived from chip SCU BUS_CLK_DIV_SEL,
 * 150MHz with the reset configuration).  WDOGTHSLD interrupts set TIMERCTLR
 * bit21; watchdog expiry sets PMC bit31 (watchdog reset cause) and requests
 * the QEMU watchdog action (system reset by default).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/watchdog/airoha-wdt.h"
#include "hw/misc/airoha-syscon.h"
#include "hw/core/sysbus.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "system/memory.h"
#include "system/watchdog.h"
#include "qapi/error.h"

#define AIROHA_WDT_MMIO_SIZE    0x100
#define AIROHA_WDT_FALLBACK_BUS 300000000ULL
#define AIROHA_WDT_FALLBACK_HZ  (AIROHA_WDT_FALLBACK_BUS / 2)

#define AIROHA_WDT_REG_CTRL     0x00
#define AIROHA_WDT_REG_LOAD     0x2c
#define AIROHA_WDT_REG_CUR      0x30
#define AIROHA_WDT_REG_THRESH   0x34
#define AIROHA_WDT_REG_RELOAD   0x38

#define TIMER3_ENABLE           BIT(5)
#define TIMER_INT_BITS          (BIT(21) | BIT(18) | BIT(17) | BIT(16))
#define TIMER3_INT              BIT(21)
#define WDT_ENABLE              BIT(25)
#define WDT_RLD                 BIT(0)

#define SCU_PMC                 0x80
#define SCU_PMC_WDOG_RST        BIT(31)
#define CHIP_SCU_BUS_CLK_DIV    0x1bc

static uint64_t airoha_wdt_freq(AirohaWdtState *s)
{
    uint64_t bus_clk = AIROHA_WDT_FALLBACK_BUS;

    if (s->chip_scu && s->chip_scu->size >= CHIP_SCU_BUS_CLK_DIV + 4) {
        uint32_t val = ldl_le_p(s->chip_scu->regs + CHIP_SCU_BUS_CLK_DIV);
        uint32_t div = val & 0x7;
        uint64_t base = (val & BIT(8)) ? 540000000ULL : 600000000ULL;

        /* Bus divider code 0 is n/a in the TRM; keep the fallback. */
        if (div) {
            bus_clk = base / (div + 1);
        }
    }

    return bus_clk / 2;
}

static uint64_t airoha_wdt_ticks_to_ns(AirohaWdtState *s, uint64_t ticks)
{
    uint64_t freq = airoha_wdt_freq(s);

    if (!freq) {
        return 0;
    }
    return muldiv64(ticks, NANOSECONDS_PER_SECOND, (uint32_t)freq);
}

static void airoha_wdt_update_irq(AirohaWdtState *s)
{
    if (s->irq) {
        qemu_set_irq(s->irq, !!(s->ctrl & TIMER3_INT));
    }
}

static void airoha_wdt_stop_timers(AirohaWdtState *s)
{
    if (s->timer) {
        timer_del(s->timer);
    }
    if (s->threshold_timer) {
        timer_del(s->threshold_timer);
    }
}

static void airoha_wdt_update_cur(AirohaWdtState *s)
{
    uint64_t elapsed_ns, elapsed_ticks, freq;
    int64_t now;

    if (!(s->ctrl & TIMER3_ENABLE)) {
        return;
    }

    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    elapsed_ns = now > s->start_ns ? (uint64_t)(now - s->start_ns) : 0;
    freq = s->tick_freq;
    elapsed_ticks = muldiv64(elapsed_ns, (uint32_t)freq,
                             NANOSECONDS_PER_SECOND);
    s->cur = elapsed_ticks >= s->start_count ? 0 :
             (uint32_t)(s->start_count - elapsed_ticks);
}

/*
 * Schedule the timeout and watchdog-threshold timers for the current
 * s->cur value, rebasing s->start_ns to now.
 */
static void airoha_wdt_schedule(AirohaWdtState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t ns;

    timer_del(s->timer);
    timer_del(s->threshold_timer);

    if (!(s->ctrl & TIMER3_ENABLE)) {
        return;
    }

    s->start_ns = now;
    s->start_count = s->cur;
    s->tick_freq = airoha_wdt_freq(s);
    if (!s->load) {
        s->cur = 0;
        return;
    }
    if (s->cur > s->load) {
        s->cur = s->load;
    }

    if (s->cur) {
        ns = airoha_wdt_ticks_to_ns(s, s->cur);
        if (!ns) {
            ns = 1;
        }
        timer_mod(s->timer, now + (int64_t)ns);
    }

    if ((s->ctrl & WDT_ENABLE) && s->threshold > 0) {
        if (s->cur > s->threshold) {
            ns = airoha_wdt_ticks_to_ns(s, s->cur - s->threshold);
            if (!ns) {
                ns = 1;
            }
            timer_mod(s->threshold_timer, now + (int64_t)ns);
        } else {
            s->ctrl |= TIMER3_INT;
        }
    }
    airoha_wdt_update_irq(s);
}

void airoha_wdt_clock_changed(AirohaWdtState *s)
{
    if (s->ctrl & TIMER3_ENABLE) {
        airoha_wdt_update_cur(s);
        airoha_wdt_schedule(s);
    }
}

static void airoha_wdt_reload(AirohaWdtState *s)
{
    s->cur = s->load;
    airoha_wdt_schedule(s);
}

static void airoha_wdt_expired(void *opaque)
{
    AirohaWdtState *s = opaque;

    s->cur = 0;
    timer_del(s->threshold_timer);

    if (!(s->ctrl & TIMER3_ENABLE)) {
        return;
    }

    if (s->ctrl & WDT_ENABLE) {
        /* Record watchdog reset cause in SCU PMC and perform reset. */
        if (s->scu) {
            airoha_syscon_update_bits(s->scu, SCU_PMC,
                                      SCU_PMC_WDOG_RST,
                                      SCU_PMC_WDOG_RST);
        }
        watchdog_perform_action();
    } else {
        /* Normal Timer3 zero event sets the W1C status bit. */
        s->ctrl |= TIMER3_INT;
        airoha_wdt_update_irq(s);
    }
}

static void airoha_wdt_threshold_expired(void *opaque)
{
    AirohaWdtState *s = opaque;

    if ((s->ctrl & TIMER3_ENABLE) && (s->ctrl & WDT_ENABLE)) {
        s->ctrl |= TIMER3_INT;
        airoha_wdt_update_irq(s);
    }
}

static void airoha_wdt_reset(DeviceState *dev)
{
    AirohaWdtState *s = AIROHA_WDT(dev);

    airoha_wdt_stop_timers(s);
    s->ctrl = 0;
    s->load = 0xffffffff;
    s->cur = 0xffffffff;
    s->threshold = 0;
    s->reload = 0;
    s->start_ns = 0;
    s->start_count = s->cur;
    s->tick_freq = airoha_wdt_freq(s);
    airoha_wdt_update_irq(s);
}

static uint64_t airoha_wdt_read(void *opaque, hwaddr addr, unsigned size)
{
    AirohaWdtState *s = opaque;

    switch (addr) {
    case AIROHA_WDT_REG_CTRL:
        return s->ctrl;
    case AIROHA_WDT_REG_LOAD:
        return s->load;
    case AIROHA_WDT_REG_CUR:
        airoha_wdt_update_cur(s);
        return s->cur;
    case AIROHA_WDT_REG_THRESH:
        return s->threshold;
    case AIROHA_WDT_REG_RELOAD:
        /* RLDWDOG is a command register; readback assumed 0. */
        return 0;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: read of unknown offset 0x%" HWADDR_PRIx "\n",
                      DEVICE(s)->canonical_path, addr);
        return 0;
    }
}

static void airoha_wdt_write(void *opaque, hwaddr addr,
                             uint64_t value, unsigned size)
{
    AirohaWdtState *s = opaque;
    uint32_t w = (uint32_t)value;

    if (device_is_in_reset(DEVICE(s))) {
        return;
    }

    switch (addr) {
    case AIROHA_WDT_REG_CTRL: {
        uint32_t old = s->ctrl;
        uint32_t new;

        if (old & TIMER3_ENABLE) {
            airoha_wdt_update_cur(s);
        }

        /* Timer3/0-2 interrupt bits are W1C status bits. */
        new = (w & ~TIMER_INT_BITS) |
              (old & TIMER_INT_BITS & ~w);
        s->ctrl = new;
        airoha_wdt_update_irq(s);

        if (!(new & TIMER3_ENABLE)) {
            airoha_wdt_stop_timers(s);
        } else if (!(old & TIMER3_ENABLE)) {
            s->cur = s->load;
            airoha_wdt_schedule(s);
        } else {
            /* Rebase timers on the current count without changing it. */
            airoha_wdt_schedule(s);
        }
        break;
    }
    case AIROHA_WDT_REG_LOAD:
        s->load = w;
        if (s->ctrl & TIMER3_ENABLE) {
            s->cur = s->load;
            airoha_wdt_schedule(s);
        }
        break;
    case AIROHA_WDT_REG_THRESH:
        if (s->ctrl & TIMER3_ENABLE) {
            airoha_wdt_update_cur(s);
        }
        s->threshold = w;
        if (s->ctrl & TIMER3_ENABLE) {
            airoha_wdt_schedule(s);
        }
        break;
    case AIROHA_WDT_REG_RELOAD:
        if (w & WDT_RLD) {
            airoha_wdt_reload(s);
        }
        s->reload = 0;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: write to unknown offset 0x%" HWADDR_PRIx
                      " value 0x%" PRIx64 "\n",
                      DEVICE(s)->canonical_path, addr, value);
        break;
    }
}

static const MemoryRegionOps airoha_wdt_ops = {
    .read = airoha_wdt_read,
    .write = airoha_wdt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void airoha_wdt_realize(DeviceState *dev, Error **errp)
{
    AirohaWdtState *s = AIROHA_WDT(dev);

    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, airoha_wdt_expired, s);
    s->threshold_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                      airoha_wdt_threshold_expired, s);
    memory_region_init_io(&s->iomem, OBJECT(s), &airoha_wdt_ops, s,
                          "airoha-wdt", AIROHA_WDT_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq);
    airoha_wdt_reset(dev);
}

static void airoha_wdt_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = airoha_wdt_realize;
    device_class_set_legacy_reset(dc, airoha_wdt_reset);
    dc->desc = "Airoha AN7581 timer/watchdog";
    set_bit(DEVICE_CATEGORY_WATCHDOG, dc->categories);
}

static const TypeInfo airoha_wdt_info = {
    .name          = TYPE_AIROHA_WDT,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AirohaWdtState),
    .class_init    = airoha_wdt_class_init,
};

static void airoha_wdt_register_types(void)
{
    type_register_static(&airoha_wdt_info);
}

type_init(airoha_wdt_register_types)
