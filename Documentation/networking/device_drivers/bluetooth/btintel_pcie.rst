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

Each case starts with fresh, unregistered PCI and HCI devices, driver
state and recovery history. ``test->priv`` points to the driver's
``struct btintel_pcie_data``. Its reset object is embedded in
``struct btintel_test_reset``. Use ``btintel_ctx(data)`` to access the
simulated registers, inject responses and inspect operation counts.

The test calls the driver's setup, interrupt and recovery functions.
KUnit static stubs replace operations at the hardware boundary::

  KUnit test task
    |
    +-- driver setup, mailbox handlers and reset worker
          |
          +-- register access  -> register bank and interrupt causes
          +-- firmware         -> download result and soft reset reply
          +-- PCI recovery     -> FLR, PLDR and reprobe results
          +-- power management -> D-state command result
          +-- device memory    -> exception dump bytes

Register access
  The register bank uses the driver's byte offsets. ``CSR(ctx, reg)``
  sets or inspects a register directly. A driver write to the hardware
  interrupt cause register clears only the bits written as ones. The
  fixture also checks that the driver programs the GP1 interrupt vector
  before unmasking GP1. Setting a cause does not deliver an interrupt:
  call the handler explicitly or let the reset worker drain the cause.

Firmware and power
  The download stub can inject a WiFi request or hardware exception
  during setup. The soft reset stub records whether the request bit was
  set and can supply a mailbox reply. With no reply the driver waits for
  its real completion timeout. A separate boot-stage register lets a test
  distinguish a missing reply from a reply followed by a stalled boot.
  The power tests control the D-state command result while the driver
  handles suspend, thaw and error recovery.

PCI recovery
  The fixture counts function level resets (FLR), product level resets
  (PLDR) and reprobes. Tests select their return values independently.
  The default reprobe result is ``-EPROBE_DEFER``. No new driver instance
  is created. Tests inspect the history left for the next probe or seed
  that history before calling setup.

Exception delivery
  The driver parses synthetic dump bytes. Tests can inspect events on
  the HCI receive queue because its work callback leaves them there.
  This checks admission and event contents up to the queue, before
  Bluetooth socket or monitor delivery.

Why the reset worker runs in the test task
------------------------------------------

KUnit static stubs apply to the calling test task. A workqueue thread
does not inherit them. Running the hardware-facing worker on that thread
would bypass the simulated registers and PCI operations.

The fixture therefore separates dispatch from execution:

1. The driver's normal queueing path takes a reset reference and queues
   ``btintel_test_work()``. This callback signals ``dispatched`` and
   drops the queued reference. Tests of queueing check that completion.
2. For tests of recovery itself, ``btintel_test_run()`` flushes the
   observer, takes a separate reference and calls the real reset worker
   synchronously. Calling this helper alone does not prove that the
   driver queued work.
3. Teardown drains work, releases the synthetic devices and checks that
   only the fixture's original reset reference remains.

Keep callbacks that touch simulated hardware in the test task. See
Documentation/dev-tools/kunit/api/functionredirection.rst for the stub API.

Example: a WiFi request during reset
------------------------------------

``btintel_test_latched_wifi()`` starts with a final Bluetooth FLR pending.
It delivers the TOP header through GP1, then places the WiFi request in
the second mailbox and sets the GP1 cause without calling the handler
again. The real worker drains the pending cause before choosing a reset.
The test checks that the driver clears GP1, performs one PLDR and no FLR,
and leaves no pending TOP action for the next probe.

This models the ordering of two notifications. Actual interrupt timing,
DMA transfers, PCI binding races and the effect of a reset on a live WiFi
connection still need integration testing.
