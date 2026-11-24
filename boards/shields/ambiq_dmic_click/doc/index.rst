.. _ambiq_dmic_click:

Ambiq DMIC Click
################

Overview
********

The DMIC Click carries a PDM digital microphone in a `mikroBUS`_ |trade|
form factor. The microphone clock is on the mikroBUS |trade| INT pin and its
data is on the PWM pin.

Requirements
************

This shield can only be used with a board that provides a mikroBUS |trade|
socket and defines a ``mikrobus_pdm`` node label for the PDM controller wired
to the mikroBUS |trade| INT and PWM pins (see :ref:`shields` for more
details).

For Ambiq boards, use the ``ambiq_mikrobus_pdm`` adapter shield to provide the
required ``mikrobus_pdm`` label. It maps PDM0 on the apollo330mP_evb,
apollo510_evb, apollo510b_evb and apollo510dL_evb.

The shield names the microphone ``dmic_dev`` and adds the ``dmic-dev`` alias,
which the DMIC samples and the DMIC API test use to find it.

Programming
***********

Set ``--shield ambiq_dmic_click`` when you invoke ``west build``. For boards
requiring the PDM adapter, specify both shields. For example:

.. zephyr-app-commands::
   :zephyr-app: samples/drivers/audio/dmic
   :board: apollo510_evb
   :shield: ambiq_mikrobus_pdm ambiq_dmic_click
   :goals: build

On these four boards, the DMIC sample and the DMIC API test also build
without the shields and use PDM0 directly, with the DMIC Click plugged in.

.. _mikroBUS:
   https://www.mikroe.com/mikrobus
