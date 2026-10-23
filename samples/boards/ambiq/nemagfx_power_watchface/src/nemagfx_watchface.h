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

/* Match AmbiqSuite GPU_FORMAT_RGB565 (lower transfer bandwidth). */
#define FB_COLOR_FORMAT NEMA_RGB565
#define FB_BYTES_PER_PIXEL 2

#define FB_RESX DT_PROP(DT_CHOSEN(zephyr_display), width)
#define FB_RESY DT_PROP(DT_CHOSEN(zephyr_display), height)

extern struct k_sem g_sem_display_start;
extern struct k_sem g_sem_display_end;

extern img_obj_t g_s_framebuffer;

#endif /* NEMAGFX_WATCHFACE_H */
