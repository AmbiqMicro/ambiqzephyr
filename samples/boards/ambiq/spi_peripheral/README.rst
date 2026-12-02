.. zephyr:code-sample:: ambiq_spi_peripheral
   :name: Ambiq SPI peripheral loopback
   :relevant-api: spi_interface

   Exchange data between an SPI controller and peripheral on the same board.

Overview
********

This sample demonstrates synchronous and asynchronous peripheral transfers.
An IOM controller sends the Ambiq command/address byte before each payload.
Data is checked in both directions. Pair two IOSFD channels for simultaneous
full-duplex transfers.

Building and running
********************

The board configuration must provide the ``controller_spi`` and
``peripheral_spi`` devicetree node labels. Set the peripheral's ``rx-channel``
property to select paired full-duplex transfers.

Set ``CONFIG_SAMPLE_SPI_RECEIVE_ONLY=y`` to run reception-only checks.

Simultaneous IOM full-duplex transfers use the controller driver's blocking
path. Successful execution prints ``SPI peripheral sample passed``.

On Apollo510 EB, the default overlay uses legacy IOS with synchronous transfers.
For the onboard IOM0-to-IOSFD loopback, use IOX mode3 and select an overlay:

* ``apollo510_eb_iosfd0.overlay``: IOSFD0 independent RX and TX.
* ``apollo510_eb_iosfd1.overlay``: IOSFD1 independent RX and TX.
* ``apollo510_eb_iosfd_full_duplex.overlay``: paired full duplex.

For example:

.. zephyr-app-commands::
   :zephyr-app: samples/boards/ambiq/spi_peripheral
   :board: apollo510_eb
   :gen-args: -DDTC_OVERLAY_FILE=boards/apollo510_eb_iosfd0.overlay
   :goals: build flash

The default EVB overlays pair IOSFD0 (TX) and IOSFD1 (RX):

* ``apollo510_evb.overlay``: paired full duplex.
* ``apollo330mP_evb.overlay``: paired full duplex.
* ``apollo510dL_evb.overlay``: paired full duplex.
