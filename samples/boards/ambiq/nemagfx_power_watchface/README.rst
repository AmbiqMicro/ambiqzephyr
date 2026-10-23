.. zephyr:code-sample:: ambiq-nemagfx-power-watchface
   :name: Ambiq NemaGFX Power Watchface
   :relevant-api: display_interface

   Analog watchface with NemaGFX/NemaVG and GPU plus MIPI-DSI power cycling.

Overview
********

This sample is a Zephyr port of the AmbiqSuite ``nemagfx_watchface`` example.
It draws an analog watch face (dial, hour/minute/second hands, and cycling
TinySVG weather icons) using raw NemaGFX and NemaVG APIs, with power
management aligned to ``pm_peripheral_demo`` / ``i2s_power_example``:

* 1 Hz refresh (``WATCHFACE_FRAME_PERIOD_MS``) so the second hand updates once
  per second while GPU, MIPI-DSI, and the CPU stay in deep idle most of the time.
* GPU wakes only to submit a command list, then returns to deep sleep.
* MIPI-DSI runtime PM: ``display_write`` get/put cycles DC/DSI around each frame.
* RGB888 framebuffer matching ``ap510_disp`` / ``nemagfx_benchmarks``.
* Tickless idle + default PM policy: ``stop0`` is ``suspend-to-idle``
  (``SLEEP_NORMAL``); ``stop1``/``stop2`` are ``suspend-to-ram``
  (``SLEEP_DEEP``). On Apollo510, idle-only states never enter deep sleep.
* Unused board peripherals (MSPI/PSRAM on non-dL boards, USB, SDIO, crypto,
  touch I2C, LEDs, buttons, WDT, …) left ``status = "disabled"``.
* Boot banner on UART, then the console is suspended for current measurement.

Time is derived from system uptime (same approach as AmbiqSuite FreeRTOS
ticks), not from an RTC. Weather icons advance once per second.

Requirements
************

* An Apollo510 EVB (``apollo510_evb``, ``apollo510b_evb``, or ``apollo510dL_evb``)
* The ``ap510_disp`` shield (CO5300 MIPI-DSI panel)

Building and Running
********************

.. zephyr-app-commands::
   :zephyr-app: samples/boards/ambiq/nemagfx_power_watchface
   :board: apollo510_evb
   :goals: build flash
   :gen-args: -DSHIELD=ap510_disp
   :compact:

.. zephyr-app-commands::
   :zephyr-app: samples/boards/ambiq/nemagfx_power_watchface
   :board: apollo510b_evb
   :goals: build flash
   :gen-args: -DSHIELD=ap510_disp
   :compact:

.. zephyr-app-commands::
   :zephyr-app: samples/boards/ambiq/nemagfx_power_watchface
   :board: apollo510dL_evb
   :goals: build flash
   :gen-args: -DSHIELD=ap510_disp
   :compact:

After flash, measure VDD_MCU while the watchface runs. Set
``SHUTDOWN_CONSOLE_FOR_POWER_MEAS`` to ``0`` in ``src/main.c`` if you need a
debug console (higher current).

Sample Output
*************

.. code-block:: console

   *** Booting Zephyr OS build ... ***
   NemaGFX power watchface started
   1 Hz refresh; GPU/MIPI-DSI power-cycled; unused periphs disabled
   Shutting down console for power measurement

Reference
*********

AmbiqSuite source:
``AmbiqSuite/boards/common5/examples/graphics/nemagfx_watchface``
