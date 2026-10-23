/*
 * Copyright (c) 2026 Ambiq Micro Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef NEMAGFX_WATCHFACE_H
#define NEMAGFX_WATCHFACE_H

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/printk.h>

#include "nema_hal.h"
#include "nema_core.h"
#include "nema_utils.h"
#include "nema_math.h"
#include "nema_graphics.h"
#include "nema_vg.h"
#include "nema_vg_tsvg.h"
#include "nema_sys_defs.h"

/*
 * Use RGB888 to match ap510_disp / CO5300 default (same as nemagfx_benchmarks).
 * AmbiqSuite used RGB565; Zephyr DSI + CO5300 path is validated for RGB888.
 */
#define FB_COLOR_FORMAT NEMA_RGB24
#define FB_BYTES_PER_PIXEL 3

#define FB_RESX DT_PROP(DT_CHOSEN(zephyr_display), width)
#define FB_RESY DT_PROP(DT_CHOSEN(zephyr_display), height)

/*
 * Target refresh period. 1 Hz matches the second hand and maximizes the
 * window where GPU, MIPI-DSI, and the CPU can stay in deep idle.
 */
#define WATCHFACE_FRAME_PERIOD_MS 1000

extern struct k_sem g_sem_display_start;
extern struct k_sem g_sem_display_end;

extern img_obj_t g_s_framebuffer;

#endif /* NEMAGFX_WATCHFACE_H */
