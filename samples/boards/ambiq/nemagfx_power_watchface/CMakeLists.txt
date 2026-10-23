# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)

# Must precede find_package so this fragment overrides ap510_disp INPUT=y.
set(EXTRA_CONF_FILE ${CMAKE_CURRENT_SOURCE_DIR}/no_touch.conf)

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
