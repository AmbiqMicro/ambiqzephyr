Ambiq Test Build Commands
#########################

This file lists simple test build commands. They apply to every Ambiq board in
this tree, not just the newest parts: the commands use the generic ``west build
-b your_board_here ... -p always`` form, and where a test depends on the board
exposing the required devicetree nodes, aliases, or sysbuild wiring, the
selected board has to provide them.

The full board list is in `../doc/ambiq/Supported_Features.rst
<../doc/ambiq/Supported_Features.rst>`_. The commands below were checked
against these board DTS files:

- ``boards/ambiq/apollo510_evb/apollo510_evb.dts``
- ``boards/ambiq/apollo510_eb/apollo510_eb.dts``
- ``boards/ambiq/apollo510L_eb/apollo510L_eb.dts``
- ``boards/ambiq/apollo510dL_evb/apollo510dL_evb.dts``
- ``boards/ambiq/apollo510b_evb/apollo510b_evb.dts``
- ``boards/ambiq/apollo330mP_evb/apollo330mP_evb.dts``

Only test paths that exist in this tree are listed here.

Related Ambiq Docs
******************

- `../README.rst <../README.rst>`_ — repository landing page
- `../doc/ambiq/README.rst <../doc/ambiq/README.rst>`_ — Ambiq documentation index
- `../doc/ambiq/Supported_Features.rst <../doc/ambiq/Supported_Features.rst>`_
- `../doc/ambiq/How_to_Build_and_Flash.rst <../doc/ambiq/How_to_Build_and_Flash.rst>`_
- `../doc/ambiq/How_to_Setup_Toolchain.rst <../doc/ambiq/How_to_Setup_Toolchain.rst>`_
- `../doc/ambiq/Bluetooth.rst <../doc/ambiq/Bluetooth.rst>`_
- `../doc/ambiq/How_to_Run_MCUBoot_Samples_and_Tests.rst <../doc/ambiq/How_to_Run_MCUBoot_Samples_and_Tests.rst>`_
- `../doc/ambiq/How_to_Run_Zephyr_MSPI_Samples_and_Tests.rst <../doc/ambiq/How_to_Run_Zephyr_MSPI_Samples_and_Tests.rst>`_
- `Release notes <https://github.com/AmbiqMicro/ambiqzephyr/releases>`_

Driver Tests
************

Crypto:

.. code-block:: console

   west build -b your_board_here tests/boards/ambiq/aes_hal_example -p always
   west build -b your_board_here tests/boards/ambiq/chacha_hal_example -p always
   west build -b your_board_here tests/boards/ambiq/cmac_hal_example -p always
   west build -b your_board_here tests/boards/ambiq/ed25519_hal_example -p always
   west build -b your_board_here tests/boards/ambiq/hkdf_hal_example -p always
   west build -b your_board_here tests/boards/ambiq/hmac_hal_example -p always
   west build -b your_board_here tests/boards/ambiq/poly1305_hal_example -p always
   west build -b your_board_here tests/boards/ambiq/root_kdf_hal_example -p always
   west build -b your_board_here tests/boards/ambiq/rsa_hal_example -p always
   west build -b your_board_here tests/boards/ambiq/sha_hal_example -p always
   west build -b your_board_here tests/boards/ambiq/srp_hal_example -p always
   west build -b your_board_here tests/boards/ambiq/x25519_hal_example -p always

The crypto HAL tests run on the CC312 boards: ``apollo510_evb``,
``apollo510b_evb``, ``apollo510dL_evb`` and ``apollo330mP_evb``.

mbedTLS with Ambiq Hardware Entropy:

.. code-block:: console

   west build -b your_board_here tests/crypto/mbedtls -p always

Elliptic Curve Crypto (secp256r1) - mbedTLS variant:

.. code-block:: console

   west build -b your_board_here tests/crypto/secp256r1 -d build/secp256r1 -p always -- -DEXTRA_CONF_FILE=mbedtls.conf

Elliptic Curve Crypto (secp256r1) - p256-m raw variant:

.. code-block:: console

   west build -b your_board_here tests/crypto/secp256r1 -d build/secp256r1_p256m -p always -- -DEXTRA_CONF_FILE=p256-m_raw.conf

These crypto tests require boards with Ambiq PUF TRNG hardware entropy
(apollo510_evb, apollo510b_evb) via board-specific configuration overlays.

DMIC:

.. code-block:: console

   west build -b your_board_here tests/drivers/audio/dmic_api -p always

On ``apollo330mP_evb``, ``apollo510_evb``, ``apollo510b_evb`` and
``apollo510dL_evb`` the test uses PDM0 on the mikroBUS socket, so a DMIC Click
has to be plugged in. To run it through the DMIC Click shield instead:

.. code-block:: console

   west build -b your_board_here tests/drivers/audio/dmic_api -T drivers.audio.dmic_api.ambiq_dmic_click -p always

GPIO:

.. code-block:: console

   west build -b your_board_here tests/drivers/gpio/gpio_basic_api -p always

MBOX:

.. code-block:: console

   west build -b your_board_here tests/drivers/mbox/mbox_data -p always

``tests/drivers/mbox/mbox_data`` uses sysbuild and needs a board with an
enabled mailbox consumer path. In the checked Ambiq DTS files, that applies to
``apollo510L_eb``, ``apollo510dL_evb``, and ``apollo330mP_evb``.

MSPI:

.. code-block:: console

   west build -b your_board_here tests/drivers/mspi/api -p always

Entropy:

.. code-block:: console

   west build -b your_board_here tests/drivers/entropy/api -p always

HWINFO:

.. code-block:: console

   west build -b your_board_here tests/drivers/hwinfo/api -p always

PWM:

.. code-block:: console

   west build -b your_board_here tests/drivers/pwm/pwm_api -p always

``tests/drivers/pwm/pwm_api`` requires a ``pwm-test`` alias on the selected
board.

SDIO:

.. code-block:: console

   west build -b your_board_here tests/subsys/sd/sdio -p always

Benchmark Tests
***************

.. code-block:: console

   west build -b your_board_here tests/benchmarks/mbedtls -p always

MCUboot, DFU, and Retention
***************************

From the Ambiq MCUboot guide:

.. code-block:: console

   west build -b your_board_here -p always -d ../build/tests/boot/test_mcuboot ./tests/boot/test_mcuboot/ -T bootloader.mcuboot
   west build -b your_board_here -p always ./tests/boot/with_mcumgr/ -d ../build/tests/boot/with_mcumgr/test_upgrade -T boot.with_mcumgr.test_upgrade
   west build -b your_board_here -p always ./tests/boot/with_mcumgr -d ../build/tests/boot/with_mcumgr/test_upgrade -T boot.with_mcumgr.test_upgrade.swap_using_offset
   west build -b your_board_here -p always ./tests/boot/mcuboot_data_sharing -d ../build/tests/boot/mcuboot_data_sharing -T bootloader.mcuboot.data.sharing
   west build -b your_board_here -p always ./tests/subsys/settings/retention/ -d ../build/tests/settings-retention
   west build -b your_board_here -p always ./tests/drivers/retained_mem/api/ -d ../build/tests/drivers/retained_mem/api
   west build -b your_board_here -p always ./tests/drivers/flash/erase_blocks/ -d ../build/tests/drivers/flash/erase-blocks
   west build -b your_board_here -p always ./tests/subsys/dfu/img_util -d ../build/tests/dfu/img_util -T dfu.image_util

The MCUboot guide includes ``tests/boot/mcuboot_recovery_retention``, but that
section is still marked ``#TODO`` in the guide, so no command is duplicated
here yet.

Pinctrl Note
************

``tests/drivers/pinctrl/api`` was checked, but its upstream ``testcase.yaml``
currently limits it to ``native_sim`` rather than Ambiq boards, so no Ambiq
``west build -b your_board_here ...`` command is listed here.
