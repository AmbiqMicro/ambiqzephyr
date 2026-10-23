/*
 * Copyright (c) 2026 Ambiq Micro Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Power-optimized NemaGFX analog watchface for Ambiq Apollo510 boards.
 *
 * Zephyr port of AmbiqSuite boards/common5/examples/graphics/nemagfx_watchface.
 * Two threads (render + display) share one framebuffer; GPU and MIPI-DSI are
 * powered only for their respective work windows.
 */

#include "nemagfx_watchface.h"
#include "render_task.h"
#include "display_task.h"

#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(nemagfx_power_watchface, LOG_LEVEL_INF);

#define RENDER_STACK_SIZE  4096
#define DISPLAY_STACK_SIZE 4096

K_THREAD_STACK_DEFINE(render_stack, RENDER_STACK_SIZE);
K_THREAD_STACK_DEFINE(display_stack, DISPLAY_STACK_SIZE);

static struct k_thread render_thread;
static struct k_thread display_thread;

K_SEM_DEFINE(g_sem_display_start, 0, 1);
K_SEM_DEFINE(g_sem_display_end, 0, 1);

int main(void)
{
	printk("NemaGFX power watchface started\n");

	k_thread_create(&display_thread, display_stack,
			K_THREAD_STACK_SIZEOF(display_stack), display_task, NULL, NULL, NULL,
			K_PRIO_PREEMPT(6), 0, K_NO_WAIT);
	k_thread_name_set(&display_thread, "display");

	k_thread_create(&render_thread, render_stack, K_THREAD_STACK_SIZEOF(render_stack),
			render_task, NULL, NULL, NULL, K_PRIO_PREEMPT(5), 0, K_NO_WAIT);
	k_thread_name_set(&render_thread, "render");

	return 0;
}
