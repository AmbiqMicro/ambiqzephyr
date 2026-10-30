/*
 * Copyright (c) 2026 Ambiq Micro Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief LVGL demo_benchmark with a 1 s deep-idle gap between scenes.
 *
 * Each demo_benchmark scene runs with GPU/DSI/PSRAM powered (per-frame
 * power cycling hangs under continuous LVGL). When a scene finishes:
 * suspend MIPI-DSI (DC+DSI), deep-sleep the GPU, half-sleep PSRAM and
 * suspend its MSPI, then k_msleep so the CPU can enter SLEEP_DEEP. The
 * kernel timer wakes the CPU; peripherals are resumed in reverse order
 * before the next scene. Do not touch panel brightness/blanking —
 * backlight is on a separate rail from VDD_MCU.
 *
 * Scene gaps are inserted by wrapping the upstream demo_benchmark scene
 * timer (no LVGL module change, no in-tree fork).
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

#include <lvgl.h>
#include <lvgl_mem.h>
#include <lvgl_zephyr.h>

#include <lv_demos.h>
#include <misc/lv_timer_private.h>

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

static lv_timer_t *scene_timer;
static lv_timer_cb_t scene_timer_orig_cb;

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
 * Only signal main — do not sleep or advance the demo here.
 */
static void scene_timer_wrap_cb(lv_timer_t *timer)
{
	lv_timer_pause(timer);
	scene_timer = timer;
	k_sem_give(&scene_gap_sem);
}

/*
 * demo_benchmark creates its scene timer last (ll head). Wrap that cb so
 * each scene expiry pauses for a deep-idle gap before the real advance.
 */
static void hook_scene_gap_timer(void)
{
	lv_timer_t *t = lv_timer_get_next(NULL);

	if (t == NULL) {
		LOG_ERR("No LVGL timer after demo_benchmark");
		scene_timer = NULL;
		scene_timer_orig_cb = NULL;
		return;
	}

	if (t->timer_cb == scene_timer_wrap_cb) {
		scene_timer = t;
		return;
	}

	scene_timer_orig_cb = t->timer_cb;
	scene_timer = t;
	lv_timer_set_cb(t, scene_timer_wrap_cb);
}

static bool scene_timer_still_listed(lv_timer_t *timer)
{
	lv_timer_t *t = NULL;

	while ((t = lv_timer_get_next(t)) != NULL) {
		if (t == timer) {
			return true;
		}
	}

	return false;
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
	hook_scene_gap_timer();
}

#if DT_NODE_HAS_STATUS_OKAY(DT_CHOSEN(ambiq_psram))
/*
 * PSRAM stays powered for LVGL assets during scenes (watchface disables it
 * on non-dL boards). Leaving it up through the gap held VDD_MCU near ~0.8 mA.
 * Half-sleep the part and deep-sleep its MSPI; resume before any XIP access.
 */
static void scene_gap_suspend_psram(void)
{
	const struct device *psram = DEVICE_DT_GET(DT_CHOSEN(ambiq_psram));
	const struct device *mspi = DEVICE_DT_GET(DT_BUS(DT_CHOSEN(ambiq_psram)));
	int ret;

	if (!device_is_ready(psram)) {
		return;
	}

	/*
	 * Runtime-enabled boards (apollo510/510b) hold a late-init get for
	 * asset relocation — put drops usage to zero and runs SUSPEND
	 * (APS half-sleep). dL clears runtime-auto; force the PM action.
	 */
	if (pm_device_runtime_is_enabled(psram)) {
		ret = pm_device_runtime_put(psram);
	} else {
		ret = pm_device_action_run(psram, PM_DEVICE_ACTION_SUSPEND);
	}
	if (ret < 0 && ret != -EALREADY) {
		LOG_WRN("PSRAM suspend failed: %d", ret);
	}

	ret = pm_device_action_run(mspi, PM_DEVICE_ACTION_SUSPEND);
	if (ret < 0 && ret != -EALREADY) {
		LOG_WRN("MSPI suspend failed: %d", ret);
	}
}

static void scene_gap_resume_psram(void)
{
	const struct device *psram = DEVICE_DT_GET(DT_CHOSEN(ambiq_psram));
	const struct device *mspi = DEVICE_DT_GET(DT_BUS(DT_CHOSEN(ambiq_psram)));
	int ret;

	/* MSPI must be awake before PSRAM half-sleep exit / XIP re-enable. */
	ret = pm_device_action_run(mspi, PM_DEVICE_ACTION_RESUME);
	if (ret < 0 && ret != -EALREADY) {
		LOG_ERR("MSPI resume failed: %d", ret);
	}

	if (pm_device_runtime_is_enabled(psram)) {
		ret = pm_device_runtime_get(psram);
	} else {
		ret = pm_device_action_run(psram, PM_DEVICE_ACTION_RESUME);
	}
	if (ret < 0 && ret != -EALREADY) {
		LOG_ERR("PSRAM resume failed: %d", ret);
	}
}
#endif /* DT_NODE_HAS_STATUS_OKAY(DT_CHOSEN(ambiq_psram)) */

static void scene_gap_deep_sleep(void)
{
	const struct device *mipi_dsi = DEVICE_DT_GET(DT_BUS(DISPLAY_NODE));
	uint32_t hal_ret;
	int ret;

	/*
	 * Scene timer is already paused. Disable other LVGL timers and give
	 * the flush thread a moment to finish any in-flight display_write
	 * before MIPI-DSI / PSRAM are suspended (avoids hang on resume).
	 */
	lvgl_lock();
	lv_timer_enable(false);
	lvgl_unlock();
	k_msleep(50);

	/*
	 * Power-down order: GPU → DSI → PSRAM → MSPI.
	 * Do not blank / set brightness — panel backlight is not on VDD_MCU.
	 */
	hal_ret = nemagfx_power_control(AM_HAL_SYSCTRL_DEEPSLEEP, true);
	if (hal_ret != AM_HAL_STATUS_SUCCESS) {
		LOG_WRN("GPU deep sleep failed: %u", hal_ret);
	}

	ret = pm_device_action_run(mipi_dsi, PM_DEVICE_ACTION_SUSPEND);
	if (ret < 0 && ret != -EALREADY) {
		LOG_WRN("MIPI-DSI suspend failed: %d", ret);
	}

#if DT_NODE_HAS_STATUS_OKAY(DT_CHOSEN(ambiq_psram))
	scene_gap_suspend_psram();
#endif

	/* 1 s idle → stop1/stop2 residency → SLEEP_DEEP; wake via kernel timer. */
	k_msleep(SCENE_GAP_MS);

	/* Wake order: MSPI → PSRAM → DSI → GPU (reverse of suspend). */
#if DT_NODE_HAS_STATUS_OKAY(DT_CHOSEN(ambiq_psram))
	scene_gap_resume_psram();
#endif

	ret = pm_device_action_run(mipi_dsi, PM_DEVICE_ACTION_RESUME);
	if (ret < 0 && ret != -EALREADY) {
		LOG_ERR("MIPI-DSI resume failed: %d", ret);
	}

	hal_ret = nemagfx_power_control(AM_HAL_SYSCTRL_WAKE, true);
	if (hal_ret != AM_HAL_STATUS_SUCCESS) {
		LOG_ERR("GPU wake failed: %u", hal_ret);
	}

	lvgl_lock();
	lv_timer_enable(true);
	lvgl_unlock();
}

static void process_scene_gap_if_pending(void)
{
	lv_timer_t *t;

	if (k_sem_take(&scene_gap_sem, K_NO_WAIT) != 0) {
		return;
	}

	scene_gap_deep_sleep();

	lvgl_lock();
	t = scene_timer;
	if (t != NULL && scene_timer_orig_cb != NULL) {
		scene_timer_orig_cb(t);

		if (scene_timer_still_listed(t)) {
			/* More scenes remain; wrap cb is still installed. */
			lv_timer_resume(t);
			lv_timer_reset(t);
		} else {
			/*
			 * Last scene deleted the timer and end_cb restarted
			 * the demo (hook_scene_gap_timer already ran there).
			 */
			if (scene_timer == t) {
				scene_timer = NULL;
				scene_timer_orig_cb = NULL;
				hook_scene_gap_timer();
			}
		}
	}
	lvgl_unlock();
}

int main(void)
{
	const struct device *display_dev = DEVICE_DT_GET(DISPLAY_NODE);

	printk("NemaGFX LVGL power benchmarks started\n");
	printk("Per-scene run, then %d ms GPU/DSI/PSRAM/CPU deep idle before next scene\n",
	       SCENE_GAP_MS);

	if (!device_is_ready(display_dev)) {
		LOG_ERR("Display device %s not ready", display_dev->name);
		return 0;
	}

	lvgl_lock();
	lv_demo_benchmark_set_end_cb(benchmark_restart_cb);
	lv_demo_benchmark();
	hook_scene_gap_timer();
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
