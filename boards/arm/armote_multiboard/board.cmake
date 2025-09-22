# Armote Multiboard board configuration
# Copyright (c) 2023 Ron Segal <ron@embedtronics.nz>
# SPDX-License-Identifier: Apache-2.0

board_runner_args(jlink "--device=STM32L073RZ" "--speed=4000")

include(${ZEPHYR_BASE}/boards/common/openocd.board.cmake)
include(${ZEPHYR_BASE}/boards/common/jlink.board.cmake)
