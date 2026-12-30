Airoha AN7581 evaluation board (``airoha-an7581``)
================================================

This machine models the AN7581/EN7581 software-visible peripherals for
Linux firmware development. It boots an AArch64 Image directly with an
external board DTB. It does not execute the Boot ROM or ATF; QEMU supplies
PSCI over SMC and enters Linux at non-secure EL2.

Supported devices
-----------------

* One to four Cortex-A53 CPUs, GICv3, architectural timers and RAM starting
  at ``0x80000000`` (512 MiB by default).
* UART1 console, SCU/chip-SCU registers, GPIO output latches and Timer3
  watchdog. Timer0-2 and external GPIO input/interrupt generation are not
  implemented. Watchdog ticks at half the bus clock: with the default
  300 MHz bus clock, a 32-bit counter supports at most 28 whole seconds.
* FE/QDMA0/QDMA1, GDM1/GSW CPU port, four LAN ports, GDM4 WAN, PCS and an
  external AS21xxx PHY model. TX supports scatter/gather, checksums and
  basic TCP segmentation. Completion queues implement selection, bounded
  occupancy, thresholds and pending-time interrupts.
* MediaTek-compatible MSDC with PIO, basic DMA and GPD/BD descriptor DMA,
  including the top register aperture at ``0x1fa0c000``.
* SNFI manual command FIFO and NFI DMA cache operations, with an SSI
  SPI-NAND device. NFI interrupt status is read-to-clear. The feature
  address FIFO command used by the prplOS driver is supported.
* Two I2C masters with an optional AT24C02 EEPROM on i2c0. Controller
  enable, ACK and interrupt status are modelled; I2C interrupt outputs are
  not wired and the supported Linux driver uses polling.
* Three PCIe host controllers and two MT7992 firmware-interface models.
  The MT7992 model has no radio medium or received wireless traffic.

Booting Linux
-------------

For example, using a board Image and DTB from the same firmware build::

  qemu-system-aarch64 -M airoha-an7581 -smp 4 -m 512M \
    -kernel Image -dtb an7581-evb.dtb \
    -append 'console=ttyS0,115200 root=/dev/ram0' \
    -display none -serial mon:stdio -nic user,model=wan0

LAN backends use ``-nic ...,model=lan1`` through ``model=lan4``. The WAN
backend uses ``model=wan0``. User networking and socket backends work
without TAP devices or privileged host network configuration.

The machine adjusts the supplied DTB to the implemented peripherals.
It preserves QDMA forwarding-buffer reservations and relocates them to
the top of RAM, keeps PCS providers needed by the Ethernet driver, removes
references to the unimplemented NPU, and enables eMMC only when a card
backend is supplied. The first 2 MiB of RAM remain excluded from Linux's
usable-memory range to match the firmware's ATF reservation. DTB fixups
are intended for AN7581 board trees, not arbitrary Arm device trees.

Storage and I2C
---------------

Attach an eMMC image using ``-drive if=sd,format=raw,file=emmc.img``. Its
layout is two 4 MiB boot partitions followed by the user area. A 128 MiB
user area therefore needs a 136 MiB image. The image contains ordinary
card blocks; partition parsing is performed by the guest.

Attach SPI-NAND with ``-drive if=mtd,format=raw,file=nand.raw``. The
default Winbond-style geometry is 2048 data bytes plus 64 OOB bytes per
page, 64 pages per block, and 1024 blocks. A raw image including OOB must
therefore contain exactly ``0x8400000`` bytes. Without a backend the flash
is erased and volatile. Programming only clears bits; erase restores
ones. Backend write failures and read-only media set program/erase failure
status. ECC errors, bad-block evolution, OTP and block-protection
policies are not modelled.

Use ``-M airoha-an7581,i2c-eeprom=on`` to attach a 256-byte EEPROM at I2C
address ``0x50``. The two masters have independent SCU reset lines.

Limits
------

This is a functional model, not a timing or throughput model. Analog
calibration, PLL locking and storage tuning are simplified. TRTCM indirect
register storage is supported, but actual QoS/rate limiting, full PPE/NPU
offload and PON data-plane operation are not. Factory calibration data
must come from an appropriate firmware/test fixture; the model does not
invent production calibration or identity data. Firmware modules that
assume unimplemented PON providers may still fault.

CPU frequency scaling is not implemented. A guest cpufreq probe failure
must not be interpreted as successful validation of DVFS. PCIe address
translation tables and complete MAC/PHY reset/link-training behavior are
also outside the current model.

Migration and saved VM state are explicitly blocked until all peripheral
state and pending operations have migration descriptions. Disk images
can still be reused across ordinary shutdown and restart.

Regression tests
----------------

Configure QEMU with tests enabled, then run::

  ninja -C build-master qemu-system-aarch64 tests/qtest/airoha-an7581-test
  QTEST_QEMU_BINARY="$PWD/build-master/qemu-system-aarch64" \
    build-master/tests/qtest/airoha-an7581-test

The qtests cover virtual-clock continuity, reset lines and byte enables,
I2C transactions, DMA ownership and failures, queue backpressure and
pending interrupts, storage checksums, read-only flash, and socket-backed
Ethernet/MIB behavior. Linux boot and user-space networking should also
be checked with both upstream and vendor AN7581 firmware images.
