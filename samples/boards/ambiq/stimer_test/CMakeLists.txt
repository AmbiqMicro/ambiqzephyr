# Copyright (c) 2026 Ambiq Micro, Inc.
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(stimer_test)

target_sources(app PRIVATE src/main.c)

# Count timer interrupts and time sys_clock_set_timeout() without touching
# the driver: every call between the kernel and the timer driver goes
# through the __wrap_ functions in src/main.c.
zephyr_ld_options(
  -Wl,--wrap=sys_clock_announce
  -Wl,--wrap=sys_clock_set_timeout
)
