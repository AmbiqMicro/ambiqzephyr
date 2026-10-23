/*
 * Copyright (c) 2026 Ambiq Micro Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "nemagfx_watchface.h"
#include "display_task.h"

#include <zephyr/drivers/display.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>

LOG_MODULE_REGISTER(watchface_display, LOG_LEVEL_INF);

#define DISPLAY_NODE DT_CHOSEN(zephyr_display)

void display_task(void *p1, void *p2, void *p3)
{
	const struct device *display_dev = DEVICE_DT_GET(DISPLAY_NODE);
	const struct device *mipi_dsi = DEVICE_DT_GET(DT_BUS(DISPLAY_NODE));
	struct display_buffer_descriptor desc;
	uint32_t frame_count = 0;
	int64_t fps_t0;
	int ret;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	if (!device_is_ready(display_dev)) {
		LOG_ERR("Display device %s not ready", display_dev->name);
		return;
	}

	if (!device_is_ready(mipi_dsi)) {
		LOG_ERR("MIPI-DSI device %s not ready", mipi_dsi->name);
		return;
	}

	ret = display_blanking_off(display_dev);
	if (ret != 0) {
		LOG_ERR("display_blanking_off failed: %d", ret);
		return;
	}

	desc.buf_size = FB_RESX * FB_RESY * FB_BYTES_PER_PIXEL;
	desc.width = FB_RESX;
	desc.height = FB_RESY;
	desc.pitch = FB_RESX;
	desc.frame_incomplete = false;

	fps_t0 = k_uptime_get();

	while (1) {
		/* Signal render thread that display is idle / FB can be reused. */
		k_sem_give(&g_sem_display_end);

		/*
		 * Power down DC/DSI while waiting for the next frame
		 * (AmbiqSuite display_task: nemadc/dsi deepsleep).
		 */
		ret = pm_device_action_run(mipi_dsi, PM_DEVICE_ACTION_SUSPEND);
		if (ret != 0 && ret != -EALREADY) {
			LOG_WRN("MIPI-DSI suspend failed: %d", ret);
		}

		k_sem_take(&g_sem_display_start, K_FOREVER);

		ret = pm_device_action_run(mipi_dsi, PM_DEVICE_ACTION_RESUME);
		if (ret != 0 && ret != -EALREADY) {
			LOG_WRN("MIPI-DSI resume failed: %d", ret);
		}

		nema_buffer_flush(&g_s_framebuffer.bo);

		ret = display_write(display_dev, 0, 0, &desc, g_s_framebuffer.bo.base_virt);
		if (ret != 0) {
			LOG_ERR("display_write failed: %d", ret);
			continue;
		}

		frame_count++;
		if ((k_uptime_get() - fps_t0) >= 1000) {
			float fps = (float)frame_count * 1000.0f /
				    (float)(k_uptime_get() - fps_t0);

			printk("Watchface FPS: %.1f\n", (double)fps);
			frame_count = 0;
			fps_t0 = k_uptime_get();
		}
	}
}
