# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(blinky)

target_sources(app PRIVATE src/main.c)

target_sources(app PRIVATE src/lib/rhs2116/src/driver_rhs2116.c)
target_include_directories(app PRIVATE src/lib/rhs2116/src)

if(CONFIG_SPI)
  target_sources(app PRIVATE src/lib/rhs2116/interface/driver_rhs2116_zephyr.c)
  target_include_directories(app PRIVATE src/lib/rhs2116/interface)
endif()
