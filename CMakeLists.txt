# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)

# Set board root for external boards if not already set
if(NOT DEFINED BOARD_ROOT)
    set(BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR})
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(mailbox_monitor)

zephyr_include_directories(src)

target_sources(app PRIVATE
    src/main.c
    src/lorawan_credentials.c
)