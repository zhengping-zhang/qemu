/*
 * Airoha AN7581 / EN7581 watchdog timer
 *
 * Register layout and enable sequence follow
 * drivers/watchdog/airoha_wdt.c:
 *
 *   TIMER_CTRL  @ 0x00 : BIT(25) WDT_ENABLE, BIT(21) WDT_TIMER_INTERRUPT,
 *                        BIT(5) WDT_TIMER_ENABLE
 *   LOAD_VALUE  @ 0x2c : reload value in watchdog ticks
 *   CUR_VALUE   @ 0x30 : current count
 *   RELOAD      @ 0x38 : BIT(0) WDT_RLD (self-clearing)
 *
 * The watchdog ticks at half the 300MHz bus clock, i.e. 150MHz.
 * The DTS reg size is 0x38, but the Linux driver accesses offset 0x38,
 * so the MMIO region is mapped as 0x40 bytes.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/watchdog/airoha-wdt.h"
#include "hw/core/sysbus.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "system/memory.h"
#include "system/watchdog.h"
#include "qapi/error.h"

#define AIROHA_WDT_MMIO_SIZE    0x40
#define AIROHA_WDT_FREQ         150000000ULL

#define AIROHA_WDT_REG_CTRL     0x00
#define AIROHA_WDT_REG_LOAD     0x2c
#define AIROHA_WDT_REG_CUR      0x30
#define AIROHA_WDT_REG_RELOAD   0x38

#define WDT_ENABLE              BIT(25)
#define WDT_TIMER_INTERRUPT     BIT(21)
#define WDT_TIMER_ENABLE        BIT(5)
#define WDT_RLD                 BIT(0)

static bool airoha_wdt_is_enabled(AirohaWdtState *s)
{
    return (s->ctrl & (WDT_ENABLE | WDT_TIMER_ENABLE)) ==
           (WDT_ENABLE | WDT_TIMER_ENABLE);
}

static uint64_t airoha_wdt_ticks_to_ns(uint64_t ticks)
{
    return muldiv64(ticks, NANOSECONDS_PER_SECOND, AIROHA_WDT_FREQ);
}

static void airoha_wdt_update_cur(AirohaWdtState *s)
{
    uint64_t elapsed_ns, elapsed_ticks;
    int64_t now;

    if (!airoha_wdt_is_enabled(s) || !s->load) {
        return;
    }

    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    elapsed_ns = now > s->start_ns ? (uint64_t)(now - s->start_ns) : 0;
    elapsed_ticks = muldiv64(elapsed_ns, AIROHA_WDT_FREQ,
                             NANOSECONDS_PER_SECOND);
    s->cur = elapsed_ticks >= s->load ? 0 :
             (uint32_t)(s->load - elapsed_ticks);
}

static void airoha_wdt_schedule(AirohaWdtState *s)
{
    uint64_t ticks;
    int64_t timeout_ns;

    if (!airoha_wdt_is_enabled(s) || !s->load) {
        timer_del(s->timer);
        return;
    }

    ticks = s->cur ? s->cur : s->load;
    timeout_ns = (int64_t)airoha_wdt_ticks_to_ns(ticks);
    if (timeout_ns <= 0) {
        timeout_ns = 1;
    }
    timer_mod(s->timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + timeout_ns);
}

static void airoha_wdt_reload(AirohaWdtState *s)
{
    s->cur = s->load;
    s->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    airoha_wdt_schedule(s);
}

static void airoha_wdt_expired(void *opaque)
{
    AirohaWdtState *s = opaque;

    s->cur = 0;
    if (airoha_wdt_is_enabled(s)) {
        watchdog_perform_action();
    }
}

static void airoha_wdt_reset(DeviceState *dev)
{
    AirohaWdtState *s = AIROHA_WDT(dev);

    if (s->timer) {
        timer_del(s->timer);
    }
    s->ctrl = 0;
    s->load = 0;
    s->cur = 0;
    s->reload = 0;
    s->start_ns = 0;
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
    case AIROHA_WDT_REG_RELOAD:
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

    switch (addr) {
    case AIROHA_WDT_REG_CTRL:
        s->ctrl = value;
        if (airoha_wdt_is_enabled(s) && s->load) {
            s->cur = s->load;
            s->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            airoha_wdt_schedule(s);
        } else {
            timer_del(s->timer);
        }
        break;
    case AIROHA_WDT_REG_LOAD:
        s->load = value;
        s->cur = value;
        s->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        airoha_wdt_schedule(s);
        break;
    case AIROHA_WDT_REG_RELOAD:
        s->reload = value & WDT_RLD;
        if (value & WDT_RLD) {
            airoha_wdt_reload(s);
        }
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
    memory_region_init_io(&s->iomem, OBJECT(s), &airoha_wdt_ops, s,
                          "airoha-wdt", AIROHA_WDT_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    airoha_wdt_reset(dev);
}

static void airoha_wdt_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = airoha_wdt_realize;
    device_class_set_legacy_reset(dc, airoha_wdt_reset);
    dc->desc = "Airoha AN7581 watchdog timer";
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
