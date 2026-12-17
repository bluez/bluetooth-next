.. SPDX-License-Identifier: GPL-2.0-only

Testing the Intel Bluetooth PCIe driver with KUnit
==================================================

The ``btintel_pcie_reset`` suite tests how the driver recovers from
controller errors and coordinates resets with WiFi. QEMU boots the test
kernel. The kernel supplies the simulated controller state, so QEMU needs
neither an Intel PCIe device model nor a physical Bluetooth controller.

From the kernel source root, run::

  ./tools/testing/kunit/kunit.py run --arch=x86_64 \
    --kunitconfig=drivers/bluetooth/tests

The configuration builds the driver and tests into the kernel.
``CONFIG_BT_INTEL_PCIE_KUNIT_TEST`` lets ``btintel_pcie.c`` include
``drivers/bluetooth/tests/btintel_pcie_kunit.c`` so the tests can call
private driver functions without exporting them.

What the fixture models
-----------------------

Each case gets synthetic HCI and PCI devices and a register bank. KUnit
static stubs redirect MMIO, firmware download, the Intel soft reset and
the two hardware reset operations. The simulated doorbell can deliver a
second mailbox word or an unrelated notification. The real driver waits
for GP1 and checks boot stage zero, including both timeout paths.

Static stubs are local to the test task. A fixture workqueue observes
dispatch and releases the queued PCI reference. Tests invoke the real
worker synchronously with another reference so hardware operations stay
in the task with the stubs. Managed cleanup drains the queue before
freeing the devices.

The tests do not perform PCI reprobe, ACPI calls or real interrupt and
DMA delivery. Validate those paths, WiFi coexistence and suspend timing
on hardware. Future suites can reuse the fixture for transport rings,
firmware parsing, coredumps and power management.
