.. zephyr:code-sample:: ambiq-nemagfx-lvgl-power-benchmarks
   :name: Ambiq NemaGFX LVGL Power Benchmarks
   :relevant-api: display_interface

   LVGL demo_benchmark with NemaGFX GPU and MIPI-DSI power cycling.

Overview
********

This sample runs the upstream LVGL ``demo_benchmark`` workload (same as
``sample.modules.lvgl.demo_benchmark``) on Apollo510 EVBs with the
``ap510_disp`` shield, using Ambiq NemaGFX draw acceleration. Board-level
power trimming follows ``nemagfx_power_watchface``.

* Each benchmark scene runs with GPU/DSI powered (continuous per-frame
  GPU/DSI power-cycling hangs the panel mid-scene).
* When a scene finishes, the sample suspends MIPI-DSI (DC+DSI), deep-sleeps
  the GPU, half-sleeps PSRAM and suspends its MSPI, then lets the CPU idle
  for **1 second** (``SLEEP_DEEP`` via ``stop1``/``stop2``). The kernel
  timer wakes the CPU; peripherals resume in reverse order before the next
  scene. Panel brightness/blanking is left alone (backlight is not on
  VDD_MCU). Between-scene gaps wrap the upstream ``demo_benchmark`` scene
  timer from ``main.c`` (LVGL module unchanged; no in-tree fork).
* Unused board peripherals (USB, SDIO, crypto, touch I2C, LEDs, buttons,
  WDT, …) left ``status = "disabled"``. MSPI/PSRAM stay enabled during
  scenes for LVGL assets, and are powered down only in the scene gap.
* Boot banner on UART, then the console is suspended for current measurement.
* When ``demo_benchmark`` finishes one full pass, the sample stops (no
  restart) and stays in deep idle for floor measurement.

Requirements
************

* An Apollo510 EVB (``apollo510_evb``, ``apollo510b_evb``, or ``apollo510dL_evb``)
* The ``ap510_disp`` shield (CO5300 MIPI-DSI panel)

Building and Running
********************

.. zephyr-app-commands::
   :zephyr-app: samples/boards/ambiq/nemagfx_lvgl_power_benchmarks
   :board: apollo510_evb
   :goals: build flash
   :gen-args: -DSHIELD=ap510_disp
   :compact:

.. zephyr-app-commands::
   :zephyr-app: samples/boards/ambiq/nemagfx_lvgl_power_benchmarks
   :board: apollo510b_evb
   :goals: build flash
   :gen-args: -DSHIELD=ap510_disp
   :compact:

.. zephyr-app-commands::
   :zephyr-app: samples/boards/ambiq/nemagfx_lvgl_power_benchmarks
   :board: apollo510dL_evb
   :goals: build flash
   :gen-args: -DSHIELD=ap510_disp
   :compact:

After flash, measure VDD_MCU while the benchmark runs. Set
``SHUTDOWN_CONSOLE_FOR_POWER_MEAS`` to ``0`` in ``src/main.c`` if you need a
debug console (higher current).

Sample Output
*************

.. code-block:: console

   *** Booting Zephyr OS build ... ***
   NemaGFX LVGL power benchmarks started
   LVGL demo_benchmark; GPU/MIPI-DSI power-cycled; unused periphs disabled
   ...
   Shutting down console for power measurement

Reference
*********

* Zephyr LVGL demos: ``samples/modules/lvgl/demos``
  (``sample.modules.lvgl.demo_benchmark``)
* Power policy: ``samples/boards/ambiq/nemagfx_power_watchface``
