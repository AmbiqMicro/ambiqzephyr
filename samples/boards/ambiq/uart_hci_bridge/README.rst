.. zephyr:code-sample:: ambiq_uart_hci_bridge
   :name: Ambiq UART HCI Bridge (DTM)
   :relevant-api: hci_raw bluetooth uart_interface

   Expose the Apollo510L / Apollo330P on-die BLE controller over UART for
   Direct Test Mode (DTM) and raw HCI access.

Overview
********

This sample turns the board into an H:4 HCI UART bridge to the on-die radio
subsystem (RSS) over IPC (not SPI EM9305 / Cooper):

* Host PC / tester sends H:4 HCI at **115200 8N1** (no hardware flow control)
* Application MCU reassembles H4 and forwards via ``CONFIG_BT_HCI_RAW``
* Controller path is ``zephyr,bt-hci`` → RSS IPC (same as other Ambiq BLE samples)

Second UART for DTM
*******************

UART0 remains the board console. DTM HCI uses **UART1**:

+------------------+---------------------------+------------------+
| Board            | DTM UART1 pins            | Console UART0    |
+==================+===========================+==================+
| apollo330mP_evb  | TX 110 / RX 111           | TX 14 / RX 15    |
+------------------+---------------------------+------------------+
| apollo510dL_evb  | TX 110 / RX 111           | TX 14 / RX 15    |
+------------------+---------------------------+------------------+
| apollo510L_eb    | TX 18 / RX 19             | TX 92 / RX 93    |
+------------------+---------------------------+------------------+

On ``apollo510L_eb``, SDIO is disabled in the overlay so pins 18/19 are free
(they are otherwise SDIF CD/WP GPIOs).

Requirements
************

* ``apollo330mP_evb``, ``apollo510dL_evb``, or ``apollo510L_eb``
* RSS / BLE controller firmware available as for other Ambiq IPC HCI apps
* External DTM / HCI tool attached to UART1 at 115200 8N1

Building and Running
********************

.. code-block:: console

   west build -b apollo330mP_evb samples/boards/ambiq/uart_hci_bridge
   west flash

Connect the DTM host to UART1. Console / LOG remain on UART0.

Expected log line::

   UART HCI bridge ready

Notes
*****

* Unlike ``samples/bluetooth/hci_uart`` (1 Mbit + RTS/CTS), this sample uses
  115200 baud without hardware flow control.
* ``bt_hci_setup()`` runs after ``bt_enable_raw()`` so Ambiq IPC NVDS / VS
  bring-up works under RAW (see ``apollox_ipc_support.c``).
* PM is disabled in ``prj.conf``. Under ``CONFIG_BT_HCI_RAW`` the driver also
  forces NVDS sleep/LP off so the controller stays responsive to HCI from
  UART1.
* On success, UART0 logs ``Host->CTRL`` when a packet is received on UART1 and
  ``CTRL->Host`` when a response is returned. If neither appears while sending
  ``01 03 0C 00``, check UART1 wiring (MCU RX = host TX on the RX pin above).
* This sample does **not** target Apollo510B / EM9305 SPI (use a SPI-oriented
  bridge if needed).
