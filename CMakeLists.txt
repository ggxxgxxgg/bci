# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(bci)

if(CONFIG_MCUMGR_TRANSPORT_BT)
  if(NOT CONFIG_BOOTLOADER_MCUBOOT OR NOT CONFIG_MCUBOOT_SIGNATURE_KEY_FILE)
    message(FATAL_ERROR "BLE OTA requires MCUboot and a private signing key. See README.md.")
  endif()
endif()

target_sources(app 
  PRIVATE 
  src/main.c
  src/app/ble.c
  src/app/rhs2116.c
  src/hal/hal_ble.c
  src/hal/hal_lt3471.c
  src/hal/hal.c
  src/task/task_bt.c
  src/task/task_sample.c
)
target_include_directories(app PRIVATE src/app)

target_sources(app PRIVATE src/lib/rhs2116/src/driver_rhs2116.c)
target_include_directories(app PRIVATE src/lib/rhs2116/src)

target_sources(app PRIVATE src/lib/rhs2116/interface/driver_rhs2116_nrfx.c)
target_include_directories(app PRIVATE src/lib/rhs2116/interface)
