.. zephyr:code-sample:: ambiq-nemagfx-lvgl-power-benchmarks
   :name: Ambiq NemaGFX LVGL Power Benchmarks
   :relevant-api: display_interface

   LVGL demo_benchmark with NemaGFX GPU and MIPI-DSI power cycling.

Overview
********

This sample runs the upstream LVGL ``demo_benchmark`` workload (same as
``sample.modules.lvgl.demo_benchmark``) on Apollo510 EVBs with the
``ap510_disp`` shield, using Ambiq NemaGFX draw acceleration. Board-level
power trimming follows ``nemagfx_power_watchface``, but **frame-level**
GPU/MIPI-DSI power cycling does **not** — continuous LVGL refresh hangs the
panel mid-scene if those blocks are powered down every frame (observed on
the logo wallpaper / rotated-image scenes).

* Unused board peripherals (USB, SDIO, crypto, touch I2C, LEDs, buttons,
  WDT, …) left ``status = "disabled"``. MSPI/PSRAM stay enabled where LVGL
  buffers need them.
* Boot banner on UART, then the console is suspended for current measurement.
* Tickless idle + default PM policy: ``stop0`` is ``suspend-to-idle``
  (``SLEEP_NORMAL``) for short gaps between LVGL frames.
  ``stop1``/``stop2`` (``SLEEP_DEEP``) require a long idle residency.
* GPU and MIPI-DSI stay powered (``CONFIG_LV_AMBIQ_GPU_POWER_SAVE=n``, no
  MIPI-DSI runtime PM enable). Use ``nemagfx_power_watchface`` to measure
  1 Hz GPU/DSI cycling instead.
* When ``demo_benchmark`` finishes (~1 minute), the sample restarts it so
  the panel keeps animating for sustained power measurement.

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
