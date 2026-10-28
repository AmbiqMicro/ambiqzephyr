/*
 * Copyright (c) 2026 Ambiq Micro Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief LVGL demo_benchmark with a 1 s deep-idle gap between scenes.
 *
 * Each demo_benchmark scene runs normally (GPU/DSI stay on — continuous
 * per-frame power-cycling hangs the panel). When a scene finishes, the
 * sample powers down the GPU, lets the CPU enter deep sleep for 1 second
 * (last frame remains on the panel), then wakes and advances to the next
 * scene. Board-level trimming matches nemagfx_power_watchface (unused
 * peripherals off, optional console suspend).
 */

#include <stdio.h>

#include <zephyr/device.h>
#include <zephyr/drivers/display.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/libc-hooks.h>
#include <zephyr/sys/printk-hooks.h>

#include <lvgl.h>
#include <lvgl_mem.h>
#include <lvgl_zephyr.h>

/* Sample-local fork (src/benchmark) with scene-gap APIs; include before lv_demos.h
 * so LV_DEMO_BENCHMARK_H is already defined and the module header is skipped.
 */
#include "benchmark/lv_demo_benchmark.h"
#include <lv_demos.h>

#include "nema_sys_defs.h"

LOG_MODULE_REGISTER(nemagfx_lvgl_power_benchmarks, LOG_LEVEL_INF);

#define DISPLAY_NODE     DT_CHOSEN(zephyr_display)
#define CONSOLE_DRAIN_MS 50
#define SCENE_GAP_MS     1000

/*
 * Cap idle sleep so a LV_NO_TIMER_READY (0xffffffff) return cannot park
 * the main loop for ~24 days and leave the panel looking frozen.
 */
#define LVGL_IDLE_SLEEP_CAP_MS 33

/*
 * Set to 0 to keep UART console for debug (raises VDD_MCU current).
 * Matches nemagfx_power_watchface / i2s_power_example practice.
 */
#define SHUTDOWN_CONSOLE_FOR_POWER_MEAS 1

K_SEM_DEFINE(scene_gap_sem, 0, 1);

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

/*
 * Called from LVGL timer context (inside lv_timer_handler / lvgl lock).
 * Only signal main — do not sleep or call LVGL advance APIs here.
 */
static void scene_gap_request_cb(void)
{
	k_sem_give(&scene_gap_sem);
}

/*
 * demo_benchmark finishes all scenes then stops; restart for sustained runs.
 * With an end cb set, the demo skips summary_display().
 */
static void benchmark_restart_cb(const lv_demo_benchmark_summary_t *summary)
{
	ARG_UNUSED(summary);

	lv_obj_clean(lv_layer_top());
	lv_demo_benchmark();
}

static void scene_gap_deep_sleep(void)
{
	uint32_t hal_ret;

	/*
	 * Safe to power-cycle the GPU here: LVGL timers are paused and no
	 * draw/flush is in flight. Leave MIPI-DSI alone so the panel keeps
	 * the last frame without a high-rate get/put storm.
	 */
	hal_ret = nemagfx_power_control(AM_HAL_SYSCTRL_DEEPSLEEP, true);
	if (hal_ret != AM_HAL_STATUS_SUCCESS) {
		LOG_WRN("GPU deep sleep failed: %u", hal_ret);
	}

	/* 1 s idle → stop1/stop2 residency (50/100 ms) → SLEEP_DEEP on Apollo510. */
	k_msleep(SCENE_GAP_MS);

	hal_ret = nemagfx_power_control(AM_HAL_SYSCTRL_WAKE, true);
	if (hal_ret != AM_HAL_STATUS_SUCCESS) {
		LOG_ERR("GPU wake failed: %u", hal_ret);
	}
}

static void process_scene_gap_if_pending(void)
{
	if (k_sem_take(&scene_gap_sem, K_NO_WAIT) != 0) {
		return;
	}

	scene_gap_deep_sleep();

	lvgl_lock();
	lv_demo_benchmark_scene_gap_done();
	lvgl_unlock();
}

int main(void)
{
	const struct device *display_dev = DEVICE_DT_GET(DISPLAY_NODE);

	printk("NemaGFX LVGL power benchmarks started\n");
	printk("Per-scene run, then %d ms GPU+CPU deep idle before next scene\n", SCENE_GAP_MS);

	if (!device_is_ready(display_dev)) {
		LOG_ERR("Display device %s not ready", display_dev->name);
		return 0;
	}

	lvgl_lock();
	lv_demo_benchmark_set_scene_gap_cb(scene_gap_request_cb);
	lv_demo_benchmark_set_end_cb(benchmark_restart_cb);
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
		process_scene_gap_if_pending();

#ifndef CONFIG_LV_Z_RUN_LVGL_ON_WORKQUEUE
		uint32_t sleep_ms;

		lvgl_lock();
		sleep_ms = lv_timer_handler();
		lvgl_unlock();

		/* Scene timer may have requested a gap during handler. */
		process_scene_gap_if_pending();

		k_msleep(MIN(sleep_ms, LVGL_IDLE_SLEEP_CAP_MS));
#else
		k_msleep(10);
#endif
	}

	return 0;
}
