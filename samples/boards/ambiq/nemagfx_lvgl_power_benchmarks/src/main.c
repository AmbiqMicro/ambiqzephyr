/*
 * Copyright (c) 2026 Ambiq Micro Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief LVGL demo_benchmark with Ambiq GPU/display power management.
 *
 * Workload matches sample.modules.lvgl.demo_benchmark. Power policy follows
 * samples/boards/ambiq/nemagfx_power_watchface: unused peripherals disabled
 * via overlays, MIPI-DSI runtime PM around display_write, GPU deep-sleep at
 * frame end (CONFIG_LV_AMBIQ_GPU_POWER_SAVE), and optional console suspend
 * after the boot banner for VDD_MCU measurement.
 */

#include <stdio.h>

#include <zephyr/device.h>
#include <zephyr/drivers/display.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/sys/libc-hooks.h>
#include <zephyr/sys/printk-hooks.h>

#include <lv_demos.h>
#include <lvgl.h>
#include <lvgl_mem.h>
#include <lvgl_zephyr.h>

LOG_MODULE_REGISTER(nemagfx_lvgl_power_benchmarks, LOG_LEVEL_INF);

#define DISPLAY_NODE     DT_CHOSEN(zephyr_display)
#define CONSOLE_DRAIN_MS 50

/*
 * Set to 0 to keep UART console for debug (raises VDD_MCU current).
 * Matches nemagfx_power_watchface / i2s_power_example practice.
 */
#define SHUTDOWN_CONSOLE_FOR_POWER_MEAS 1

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
	 * thread spin in uart_poll_out and starve LVGL.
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

static int enable_mipi_dsi_runtime_pm(void)
{
	const struct device *mipi_dsi = DEVICE_DT_GET(DT_BUS(DISPLAY_NODE));
	int ret;

	if (!device_is_ready(mipi_dsi)) {
		LOG_ERR("MIPI-DSI device %s not ready", mipi_dsi->name);
		return -ENODEV;
	}

	/*
	 * Enable runtime PM on MIPI-DSI so co5300 display_write() get/put
	 * cycles DC/DSI around each flush (same pattern as power watchface).
	 */
	ret = pm_device_runtime_enable(mipi_dsi);
	if (ret != 0 && ret != -EALREADY) {
		LOG_WRN("MIPI-DSI runtime PM enable failed: %d", ret);
		return ret;
	}

	return 0;
}

int main(void)
{
	const struct device *display_dev = DEVICE_DT_GET(DISPLAY_NODE);
	int ret;

	printk("NemaGFX LVGL power benchmarks started\n");
	printk("LVGL demo_benchmark; GPU/MIPI-DSI power-cycled; unused periphs disabled\n");

	if (!device_is_ready(display_dev)) {
		LOG_ERR("Display device %s not ready", display_dev->name);
		return 0;
	}

	ret = enable_mipi_dsi_runtime_pm();
	if (ret != 0) {
		return 0;
	}

	lvgl_lock();
	lv_demo_benchmark();
#ifndef CONFIG_LV_Z_RUN_LVGL_ON_WORKQUEUE
	lv_timer_handler();
#endif
	lvgl_unlock();

	display_blanking_off(display_dev);
#ifdef CONFIG_LV_Z_MEM_POOL_SYS_HEAP
	lvgl_print_heap_info(false);
#else
	printf("lvgl in malloc mode\n");
#endif

#if SHUTDOWN_CONSOLE_FOR_POWER_MEAS
	shutdown_console_for_power_meas();
#endif

	while (1) {
#ifndef CONFIG_LV_Z_RUN_LVGL_ON_WORKQUEUE
		uint32_t sleep_ms;

		lvgl_lock();
		sleep_ms = lv_timer_handler();
		lvgl_unlock();

		k_msleep(MIN(sleep_ms, INT32_MAX));
#else
		k_msleep(10);
#endif
	}

	return 0;
}
