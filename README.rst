.. zephyr:code-sample:: rhs2116_emg
   :name: RHS2116 Bluetooth EMG peripheral
   :relevant-api: bluetooth

   Stream 16 channels of RHS2116 AC ADC samples over Bluetooth LE.

Overview
********

The application advertises as ``CQUT BCI LowPower`` at 0 dBm and exposes
FADE, Battery Service and Device Information Service. The battery level
is the Zephyr default (100%) until the board has a configured battery
measurement input. Application logging is disabled.
FAD1 accepts JSON commands, FAD2 notifies JSON replies, and FAD3 notifies
421-byte sample packets. A packet begins with ``0x02`` followed by ten
big-endian records. Each record contains a 64-bit scheduled sampling
timestamp in microseconds since boot, a 16-bit channel count of 16, and 16 unsigned 16-bit AC ADC
values in channel order. The default scan rate is 500 Hz per channel.
Command 8 accepts integer rates from 100 to 2000 Hz and supports
conversion flags, analog bandwidth and DSP cutoff settings.
The periodic kernel timer wakes the sampling thread. The timer period
is rounded to a kernel tick. A work item sends the buffered packets.

The nRF52833 board overlay configures SPI3 with MOSI on P0.13, MISO on
P0.20, SCK on P0.17 and active-low CS on P0.15. At startup the firmware
holds RHS2116 stimulation disabled on P0.24, enables the LT3471 on P0.08
and waits 100 ms. It then enables the RHS2116 VDD switch on P0.31 and waits
another 10 ms before initializing the chip. If chip initialization fails,
both supplies remain enabled and BLE remains available for diagnostics.

Building and Running
********************

.. zephyr-app-commands::
   :zephyr-app: .
   :board: nrf52833dk/nrf52833
   :goals: build flash
   :compact:

After flashing, open RTT channel 0 and reset. Look for
``LT3471 enabled, RHS2116 ready``. Connect the host, negotiate ATT MTU
424 or higher, and subscribe to FAD2 and FAD3. Send command 8 with
``sr=500`` to set the rate, command 3 to start and command 5 to stop.
RTT reports sampling overruns and notification errors.

Bluetooth OTA
*************

OTA builds add the standard MCUmgr SMP GATT service to the existing
``CQUT BCI LowPower`` device. The regular build continues to use ``prj.conf``.
The OTA build uses MCUboot, the board's two application slots, and signed
application images. SMP requires BLE pairing and link encryption. A phone
may need to pair again after reconnecting.

Build and sign
==============

Keep a project ECDSA P-256 signing key outside the repository and back it
up securely. Generate it once if you do not already have a key::

   mkdir -p ~/.config/blinky-ota
   (umask 077 && imgtool keygen -t ecdsa-p256 -k ~/.config/blinky-ota/signing.pem)

Run the following from a configured west workspace, with ``app`` set to the
absolute path of this repository. Use a separate build directory for each
version. The two quoted Kconfig values below must reach CMake as strings::

   app=/path/to/blinky
   key=~/.config/blinky-ota/signing.pem
   version=1.0.0
   west build --sysbuild -b nrf52833dk/nrf52833 \
     -d "$app/build/ota-$version" "$app" -- \
     -DSB_CONF_FILE="$app/ota/sysbuild.conf" \
     -Dblinky_EXTRA_CONF_FILE="$app/ota/app.conf" \
     "-DSB_CONFIG_BOOT_SIGNATURE_KEY_FILE=\"$key\"" \
     "-Dblinky_CONFIG_MCUBOOT_IMGTOOL_SIGN_VERSION=\"$version\""

Use the same signing key and increase ``version`` for each update, for
example from ``1.0.0`` to ``1.0.1``.

First installation and phone updates
====================================

1. For the first installation, use SWD and run
   ``west flash -d "$app/build/ota-$version"`` to flash MCUboot and the
   signed application. Boot the device and check its active version in
   nRF Connect Device Manager.
2. For subsequent updates, stop acquisition and disconnect the computer
   client. Connect with Nordic nRF Connect Device Manager and follow the
   phone's BLE pairing prompt. Select the new build's
   ``blinky/zephyr/zephyr.signed.bin`` in Firmware Upgrade.
3. Use the phone's **Test Only** mode to upload and reboot into the new
   image. Reconnect to verify the active version. Disconnect the phone
   and use the existing computer client to check acquisition.
4. Reconnect the phone, then confirm the active image. For rollback
   testing, reset the trial image before confirming and verify that the
   previous version resumes. If an upload is interrupted, reconnect and
   repeat the upload before requesting a test boot.

Keep the matching initial installation build for SWD recovery. After
installing MCUboot, use the OTA build for SWD updates so the application
is linked and signed for the primary slot.
