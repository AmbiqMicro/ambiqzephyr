.. zephyr:code-sample:: ambiq-nemagfx-power-watchface
   :name: Ambiq NemaGFX Power Watchface
   :relevant-api: display_interface

   Analog watchface with NemaGFX/NemaVG and GPU plus MIPI-DSI power cycling.

Overview
********

This sample is a Zephyr port of the AmbiqSuite ``nemagfx_watchface`` example.
It draws an analog watch face (dial, hour/minute/second hands, and cycling
TinySVG weather icons) using raw NemaGFX and NemaVG APIs, with the same
power-cycling pattern as AmbiqSuite:

* GPU wakes only to submit a command list, then returns to deep sleep.
* MIPI-DSI (and display controller where applicable) wakes only for frame
  transfer via Zephyr ``pm_device`` suspend/resume.
* Render and display run as two Zephyr threads synchronized on a single
  framebuffer with binary semaphores; the CPU can idle-sleep between
  handshakes when ``CONFIG_PM`` is enabled.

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

Sample Output
*************

.. code-block:: console

   *** Booting Zephyr OS build ... ***
   NemaGFX power watchface started
   Watchface FPS: 28.5

Reference
*********

AmbiqSuite source:
``AmbiqSuite/boards/common5/examples/graphics/nemagfx_watchface``
