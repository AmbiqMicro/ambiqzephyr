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
 * powered only for their respective work windows. Unused board peripherals
 * are left disabled via overlays; after the boot banner the console UART is
 * suspended so VDD_MCU reflects watchface running power.
 */

#include "nemagfx_watchface.h"
#include "render_task.h"
#include "display_task.h"

#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/libc-hooks.h>
#include <zephyr/sys/printk-hooks.h>

LOG_MODULE_REGISTER(nemagfx_power_watchface, LOG_LEVEL_INF);

#define RENDER_STACK_SIZE  4096
#define DISPLAY_STACK_SIZE 4096
#define CONSOLE_DRAIN_MS   50

/*
 * Set to 0 to keep UART console for debug (raises VDD_MCU current).
 * Matches i2s_power_example / pm measurement practice.
 */
#define SHUTDOWN_CONSOLE_FOR_POWER_MEAS 1

K_THREAD_STACK_DEFINE(render_stack, RENDER_STACK_SIZE);
K_THREAD_STACK_DEFINE(display_stack, DISPLAY_STACK_SIZE);

static struct k_thread render_thread;
static struct k_thread display_thread;

K_SEM_DEFINE(g_sem_display_start, 0, 1);
K_SEM_DEFINE(g_sem_display_end, 0, 1);

#if SHUTDOWN_CONSOLE_FOR_POWER_MEAS
/*
 * After UART is suspended, uart_ambiq poll_out busy-waits forever on TXFF.
 * Drop printk/stdout so nothing touches the powered-down UART.
 */
static int console_out_drop(int c)
{
	ARG_UNUSED(c);
	return c;
}

static void shutdown_console_for_power_meas(void)
{
	const struct device *cons = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));
	struct log_backend const *backend;
	int ret;

	printk("Shutting down console for power measurement\n");

	/* Drain deferred log before disabling the backend / suspending UART. */
	while (log_data_pending()) {
		(void)log_process();
	}
	k_msleep(CONSOLE_DRAIN_MS);

	/*
	 * LOG_BACKEND_DEFINE(log_backend_uart, ...) — name is "log_backend_uart",
	 * not "uart". Leaving the backend active after suspend lets the logging
	 * thread spin in uart_poll_out and starve display/render.
	 */
	backend = log_backend_get_by_name("log_backend_uart");
	if (backend != NULL) {
		log_backend_disable(backend);
	}

	__printk_hook_install(console_out_drop);
	__stdout_hook_install(console_out_drop);

	if (!device_is_ready(cons)) {
		return;
	}

	ret = pm_device_action_run(cons, PM_DEVICE_ACTION_SUSPEND);
	if (ret < 0) {
		ARG_UNUSED(ret);
	}
}
#endif /* SHUTDOWN_CONSOLE_FOR_POWER_MEAS */

int main(void)
{
	printk("NemaGFX power watchface started\n");
	printk("1 Hz refresh; GPU/MIPI-DSI power-cycled; unused periphs disabled\n");

#if SHUTDOWN_CONSOLE_FOR_POWER_MEAS
	shutdown_console_for_power_meas();
#endif

	k_thread_create(&display_thread, display_stack,
			K_THREAD_STACK_SIZEOF(display_stack), display_task, NULL, NULL, NULL,
			K_PRIO_PREEMPT(6), 0, K_NO_WAIT);
	k_thread_name_set(&display_thread, "display");

	k_thread_create(&render_thread, render_stack, K_THREAD_STACK_SIZEOF(render_stack),
			render_task, NULL, NULL, NULL, K_PRIO_PREEMPT(5), 0, K_NO_WAIT);
	k_thread_name_set(&render_thread, "render");

	return 0;
}
