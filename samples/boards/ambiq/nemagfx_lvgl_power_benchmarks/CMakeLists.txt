# Copyright (c) 2026 Ambiq Micro Inc.
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)

# Must precede find_package so this fragment overrides ap510_disp INPUT=y.
set(EXTRA_CONF_FILE ${CMAKE_CURRENT_SOURCE_DIR}/no_touch.conf)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(nemagfx_lvgl_power_benchmarks)

set(LVGL_DIR ${ZEPHYR_LVGL_MODULE_DIR})

target_sources(app PRIVATE
	src/main.c
	# Sample-local fork of LVGL demo_benchmark with between-scene gap hooks.
	src/benchmark/lv_demo_benchmark.c
)

target_include_directories(app PRIVATE
	src
	src/benchmark
	${LVGL_DIR}
	${LVGL_DIR}/demos/
	${ZEPHYR_HAL_AMBIQ_MODULE_DIR}/components/graphics/NemaGFX_SDK/port
)

# Benchmark assets + widgets slideshow (LV_USE_DEMO_WIDGETS) still come from LVGL.
target_sources(app PRIVATE
	${LVGL_DIR}/demos/benchmark/assets/img_benchmark_avatar.c
	${LVGL_DIR}/demos/benchmark/assets/img_benchmark_lvgl_logo_argb.c
	${LVGL_DIR}/demos/benchmark/assets/img_benchmark_lvgl_logo_rgb.c
	${LVGL_DIR}/demos/benchmark/assets/lv_font_benchmark_montserrat_12_aligned.c
	${LVGL_DIR}/demos/benchmark/assets/lv_font_benchmark_montserrat_14_aligned.c
	${LVGL_DIR}/demos/benchmark/assets/lv_font_benchmark_montserrat_16_aligned.c
	${LVGL_DIR}/demos/benchmark/assets/lv_font_benchmark_montserrat_18_aligned.c
	${LVGL_DIR}/demos/benchmark/assets/lv_font_benchmark_montserrat_20_aligned.c
	${LVGL_DIR}/demos/benchmark/assets/lv_font_benchmark_montserrat_24_aligned.c
	${LVGL_DIR}/demos/benchmark/assets/lv_font_benchmark_montserrat_26_aligned.c
	${LVGL_DIR}/demos/widgets/assets/img_clothes.c
	${LVGL_DIR}/demos/widgets/assets/img_demo_widgets_avatar.c
	${LVGL_DIR}/demos/widgets/assets/img_demo_widgets_needle.c
	${LVGL_DIR}/demos/widgets/assets/img_lvgl_logo.c
	${LVGL_DIR}/demos/widgets/lv_demo_widgets.c
)
