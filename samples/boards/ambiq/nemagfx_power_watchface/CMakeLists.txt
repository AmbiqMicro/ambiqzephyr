# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(nemagfx_power_watchface)

target_include_directories(app PRIVATE
  src
  src/generated
  ${ZEPHYR_HAL_AMBIQ_MODULE_DIR}/components/graphics/NemaGFX_SDK/headers/include/tsi/common
)

target_sources(app PRIVATE
  src/main.c
  src/render_task.c
  src/display_task.c
  src/nema_utils_port.c
)
