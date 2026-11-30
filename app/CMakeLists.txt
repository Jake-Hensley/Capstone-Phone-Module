# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)

# Out-of-tree board: boards/beacon/beacon_phone
list(APPEND BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR})

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(central)

target_sources(app PRIVATE
  src/main.c
  src/usb_dev.c
  src/lmx2582.c
  src/txctl.c
)

target_include_directories(app PRIVATE inc)

zephyr_library_include_directories(${ZEPHYR_BASE}/samples/bluetooth)
