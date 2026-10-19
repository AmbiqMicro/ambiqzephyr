.. _sample_flash_5_click:

Flash 5 Click (MIKROE-3780) SPI NAND Sample
###########################################

Overview
********

This sample exercises the Winbond W25N01GV 1Gbit SPI NAND flash on the
MikroElektronika `Flash 5 Click`_ board (MIKROE-3780) via the
:ref:`mikroe_flash_5_click_shield` shield.

It uses the Zephyr :ref:`flash_api` to:

1. Find a good erase block, skipping blocks marked bad.
2. Erase the block and verify that it reads back erased.
3. Write two pages with a test pattern.
4. Read the pages back and verify byte-for-byte correctness.

Requirements
************

* A board with a mikroBUS |trade| socket that exposes a ``mikrobus_spi``
  node label.
* The :ref:`mikroe_flash_5_click_shield` shield.
* The mikroBUS |trade| level shifter set to 3.3 V. The W25N01GV is a 3.3 V
  device.
* The mikroBUS |trade| PWM pin held high. The click wires it to the W25N01GV
  ``HOLD#`` pin. On Ambiq EVBs the shield's board overlay hogs it high.

Building and Running
********************

Build with the shield for your target board, for example:

.. zephyr-app-commands::
   :zephyr-app: samples/boards/ambiq/flash_5_click
   :board: apollo510_evb
   :shield: ambiq_mikrobus_spi, mikroe_flash_5_click
   :goals: build flash
   :compact:

Sample Output
*************

.. code-block:: console

   Flash 5 Click sample - W25N01GV 1Gbit SPI NAND
   ===============================================
   Test block at 0x07fe0000
   Flash 5 Click Erase PASSED
   Flash 5 Click Write PASSED
   Flash 5 Click Read PASSED
   All 4096 bytes verified successfully.

.. _Flash 5 Click:
   https://www.mikroe.com/flash-5-click
