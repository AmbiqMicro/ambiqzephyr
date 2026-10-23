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
#include <zephyr/pm/device_runtime.h>

LOG_MODULE_REGISTER(watchface_display, LOG_LEVEL_INF);

#define DISPLAY_NODE DT_CHOSEN(zephyr_display)

void display_task(void *p1, void *p2, void *p3)
{
	const struct device *display_dev = DEVICE_DT_GET(DISPLAY_NODE);
	const struct device *mipi_dsi = DEVICE_DT_GET(DT_BUS(DISPLAY_NODE));
	struct display_buffer_descriptor desc;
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

	ret = display_set_brightness(display_dev, 0xff);
	if (ret != 0) {
		LOG_WRN("display_set_brightness failed: %d", ret);
	}

	/*
	 * Enable runtime PM on MIPI-DSI so co5300 display_write() get/put
	 * cycles DC/DSI around each frame (AmbiqSuite display_task pattern)
	 * without a brittle force suspend/resume around the semaphore wait.
	 */
	ret = pm_device_runtime_enable(mipi_dsi);
	if (ret != 0 && ret != -EALREADY) {
		LOG_WRN("MIPI-DSI runtime PM enable failed: %d", ret);
	}

	desc.buf_size = FB_RESX * FB_RESY * FB_BYTES_PER_PIXEL;
	desc.width = FB_RESX;
	desc.height = FB_RESY;
	desc.pitch = FB_RESX;
	desc.frame_incomplete = false;

	while (1) {
		/* Signal render thread that display is idle / FB can be reused. */
		k_sem_give(&g_sem_display_end);

		k_sem_take(&g_sem_display_start, K_FOREVER);

		nema_buffer_flush(&g_s_framebuffer.bo);

		ret = display_write(display_dev, 0, 0, &desc, g_s_framebuffer.bo.base_virt);
		if (ret != 0) {
			LOG_ERR("display_write failed: %d", ret);
		}
	}
}
