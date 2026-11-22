# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.20.0)
list(APPEND DTS_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../..")
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(rhs2116_examples)

set(RHS2116_EXAMPLE probe CACHE STRING "RHS2116 example: probe, single, or scan")
set_property(CACHE RHS2116_EXAMPLE PROPERTY STRINGS probe single scan)
if(NOT RHS2116_EXAMPLE MATCHES "^(probe|single|scan)$")
  message(FATAL_ERROR "RHS2116_EXAMPLE must be probe, single, or scan")
endif()

target_sources(app PRIVATE
  main.c
  ${RHS2116_EXAMPLE}.c
  ../src/driver_rhs2116.c
  ../interface/driver_rhs2116_zephyr.c
)
target_include_directories(app PRIVATE ../src ../interface)
