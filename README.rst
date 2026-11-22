.. zephyr:code-sample:: rhs2116_emg
   :name: RHS2116 Bluetooth EMG peripheral
   :relevant-api: bluetooth

   Stream 16 channels of RHS2116 AC ADC samples over Bluetooth LE.

Overview
********

The application advertises as ``NRF52-BT-TEST`` with the FADE service.
FAD1 accepts JSON commands, FAD2 notifies JSON replies, and FAD3 notifies
421-byte sample packets. A packet begins with ``0x02`` followed by ten
big-endian records. Each record contains a 64-bit uptime timestamp in
microseconds, a 16-bit channel count of 16, and 16 unsigned 16-bit AC ADC
values in channel order. The nominal scan rate is 1 kHz.

The nRF52833 board overlay configures SPI3 with MOSI on P0.13, MISO on
P0.20, SCK on P0.17 and active-low CS on P0.15. At startup the firmware
holds RHS2116 stimulation disabled on P0.24, enables the LT3471 on P0.08
and waits 100 ms before initializing the RHS2116. If chip initialization
fails, it disables the LT3471 and leaves BLE available for diagnostics.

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
``sr=1000`` to check the rate, command 3 to start and command 5 to stop.
RTT reports sampling overruns and notification errors.
