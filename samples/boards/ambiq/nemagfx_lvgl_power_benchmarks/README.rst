.. zephyr:code-sample:: ambiq-nemagfx-lvgl-power-benchmarks
   :name: Ambiq NemaGFX LVGL Power Benchmarks
   :relevant-api: display_interface

   LVGL demo_benchmark with NemaGFX GPU and MIPI-DSI power cycling.

Overview
********

This sample runs the upstream LVGL ``demo_benchmark`` workload (same as
``sample.modules.lvgl.demo_benchmark``) on Apollo510 EVBs with the
``ap510_disp`` shield, using Ambiq NemaGFX draw acceleration. Power management
follows ``nemagfx_power_watchface``:

* ``CONFIG_LV_AMBIQ_GPU_POWER_SAVE``: GPU wakes for draw work and returns to
  deep sleep at frame end.
* MIPI-DSI runtime PM: ``display_write`` get/put cycles DC/DSI around each
  flush (CO5300 driver).
* Tickless idle + default PM policy: ``stop0`` is ``suspend-to-idle``
  (``SLEEP_NORMAL``); ``stop1``/``stop2`` are ``suspend-to-ram``
  (``SLEEP_DEEP``). On Apollo510, idle-only states never enter deep sleep.
* Unused board peripherals (USB, SDIO, crypto, touch I2C, LEDs, buttons,
  WDT, …) left ``status = "disabled"``. MSPI/PSRAM stay enabled where LVGL
  buffers need them.
* Boot banner on UART, then the console is suspended for current measurement.

Unlike the 1 Hz watchface, this sample keeps the continuous LVGL benchmark
animation so VDD_MCU reflects GPU-accelerated UI load with peripherals and
console trimmed for measurement.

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
