.. zephyr:code-sample:: ambiq_uart_hci_bridge
   :name: Ambiq UART HCI Bridge (DTM)
   :relevant-api: hci_raw bluetooth uart_interface

   Expose the Ambiq BLE controller over a second UART for Direct Test Mode
   (DTM) and raw HCI access (RSS IPC or EM9305 SPI, per board).

Overview
********

This sample turns the board into an H:4 HCI UART bridge:

* Host PC / tester sends H:4 HCI at **115200 8N1** (no hardware flow control)
* Application MCU reassembles H4 and forwards via ``CONFIG_BT_HCI_RAW``
* Controller path is ``zephyr,bt-hci`` (RSS IPC on 510L/330P, EM9305 SPI on
  ``apollo510b_evb``)

Second UART for DTM
*******************

Console stays on the board default UART. DTM HCI uses a second UART:

+------------------+---------------------------+------------------+
| Board            | DTM HCI UART / pins       | Console          |
+==================+===========================+==================+
| apollo330mP_evb  | UART1 TX 110 / RX 111     | UART0 TX 14/15   |
+------------------+---------------------------+------------------+
| apollo510dL_evb  | UART1 TX 110 / RX 111     | UART0 TX 14/15   |
+------------------+---------------------------+------------------+
| apollo510L_eb    | UART1 TX 18 / RX 19       | UART0 TX 92/93   |
+------------------+---------------------------+------------------+
| apollo510b_evb   | UART0 TX 0 / RX 2         | UART1 TX 12/14   |
+------------------+---------------------------+------------------+

On ``apollo510L_eb``, SDIO is disabled in the overlay so pins 18/19 are free
(they are otherwise SDIF CD/WP GPIOs).

On ``apollo510b_evb``, UART0 uses the BSP HDR_UART0 pins (TX 0 / RX 2).
Console stays on the COM UART1 (TX 12 / RX 14).

Requirements
************

* ``apollo330mP_evb``, ``apollo510dL_evb``, ``apollo510L_eb``, or
  ``apollo510b_evb``
* BLE controller firmware / EM9305 as for other Ambiq HCI apps on that board
* External DTM / HCI tool attached to the DTM UART at 115200 8N1

Building and Running
********************

.. code-block:: console

   west build -b apollo330mP_evb samples/boards/ambiq/uart_hci_bridge
   west flash

   west build -b apollo510b_evb samples/boards/ambiq/uart_hci_bridge
   west flash

Connect the DTM host to the DTM HCI UART pins above. Console / LOG remain on
the board console UART.

Expected log line::

   UART HCI bridge ready

Notes
*****

* Unlike ``samples/bluetooth/hci_uart`` (1 Mbit + RTS/CTS), this sample uses
  115200 baud without hardware flow control.
* ``bt_hci_setup()`` runs after ``bt_enable_raw()`` so Ambiq controller bring-up
  (IPC NVDS / EM9305 VSCs) works under RAW.
* System PM / runtime PM are disabled in ``prj.conf`` so the DTM UART stays
  awake. ``apollo510b_evb`` re-enables ``CONFIG_PM_DEVICE`` only (OTP/crypto
  power domains). Under ``CONFIG_BT_HCI_RAW`` the IPC path also forces NVDS
  sleep/LP off so the controller stays responsive to HCI from the DTM UART.
* On success, the console logs ``Host->CTRL`` when a packet is received on the
  DTM UART and ``CTRL->Host`` when a response is returned. A simple DTM smoke
  test is HCI Reset (H:4 ``01 03 0C 00``). If neither log appears after that
  command, check DTM UART wiring (MCU RX = host TX on the RX pin above).
