/*
 * Copyright (c) 2025 Ambiq Micro Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT chipone_co5300

#include <zephyr/kernel.h>
#include <zephyr/drivers/display.h>
#include <zephyr/drivers/mipi_dsi.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#ifdef CONFIG_PM
#include <zephyr/pm/policy.h>
#endif

LOG_MODULE_REGISTER(co5300, CONFIG_DISPLAY_LOG_LEVEL);

/* Users can adjust the length as needed */
#define CO5300_MAX_CMD_LEN 32

struct co5300_config {
#if (DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(chipone_co5300, mipi_dsi))
	const struct device *mipi_dsi;
	const struct mipi_dsi_device device;
	uint8_t channel;
#elif (DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(chipone_co5300, spi))
	struct spi_dt_spec spi;
#endif
	const struct gpio_dt_spec reset;
	uint32_t rotation;
	uint16_t x_offset;
	uint16_t y_offset;
};
struct co5300_data {
	uint16_t xstart;
	uint16_t ystart;
	uint16_t width;
	uint16_t height;
	enum display_pixel_format pixel_format;
	enum display_orientation orientation;
	bool deep_sleep_locked;
	/* True after blanking_on released the panel / DSI retain until restore. */
	bool blanked;
};

static void co5300_lock_deep_sleep(struct co5300_data *data)
{
#ifdef CONFIG_PM
	if (data->deep_sleep_locked) {
		return;
	}
	/*
	 * Apollo5 suspend-to-ram powers down DISP/DSI. Keep the core out of
	 * that state while the panel is supposed to stay visible.
	 */
	pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);
	data->deep_sleep_locked = true;
#else
	ARG_UNUSED(data);
#endif
}

static void co5300_unlock_deep_sleep(struct co5300_data *data)
{
#ifdef CONFIG_PM
	if (!data->deep_sleep_locked) {
		return;
	}
	pm_policy_state_lock_put(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);
	data->deep_sleep_locked = false;
#else
	ARG_UNUSED(data);
#endif
}

static inline int co5300_dcs_write(const struct device *dev, uint8_t cmd, const void *buf,
				   size_t len)
{
	const struct co5300_config *cfg = dev->config;
	int ret;

#if (DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(chipone_co5300, mipi_dsi))
	ret = mipi_dsi_dcs_write(cfg->mipi_dsi, cfg->channel, cmd, buf, len);
	if (ret < 0) {
		LOG_ERR("DCS 0x%x write failed! (%d)", cmd, ret);
		return ret;
	}
#elif (DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(chipone_co5300, spi))

	struct spi_buf tx_buf = {.buf = NULL, .len = 0};

	struct spi_buf_set tx_bufs = {.buffers = &tx_buf, .count = 1};

	if ((cmd == MIPI_DCS_WRITE_MEMORY_START) || (cmd == MIPI_DCS_WRITE_MEMORY_CONTINUE)) {
		tx_buf.buf = (void *)&cmd;
		tx_buf.len = 1;
		ret = spi_write_dt(&cfg->spi, &tx_bufs);
		if (ret < 0) {
			LOG_ERR("Command 0x%x write failed! (%d)", cmd, ret);
			return ret;
		}

		tx_buf.buf = (void *)buf;
		tx_buf.len = len;
	} else {
		uint8_t ui8Buf[CO5300_MAX_CMD_LEN];

		ui8Buf[0] = cmd;
		if (len >= CO5300_MAX_CMD_LEN) {
			LOG_ERR("Insufficient buf memory.");
			return -ENOMEM;
		}
		memcpy((void *)&ui8Buf[1], buf, len);

		tx_buf.buf = ui8Buf;
		tx_buf.len = len + 1;
	}

	ret = spi_write_dt(&cfg->spi, &tx_bufs);
	if (ret < 0) {
		LOG_ERR("Command 0x%x write failed! (%d)", cmd, ret);
		return ret;
	}
#endif
	return ret;
}

static inline int co5300_generic_write(const struct device *dev, const void *buf, size_t len)
{
	const struct co5300_config *cfg = dev->config;
	int ret;

#if (DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(chipone_co5300, mipi_dsi))
	ret = mipi_dsi_generic_write(cfg->mipi_dsi, cfg->channel, buf, len);
	if (ret < 0) {
		LOG_ERR("Generic write failed!");
		return ret;
	}
#elif (DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(chipone_co5300, spi))
	struct spi_buf tx_buf = {.buf = (void *)buf, .len = len};

	struct spi_buf_set tx_bufs = {.buffers = &tx_buf, .count = 1};

	ret = spi_write_dt(&cfg->spi, &tx_bufs);
	if (ret < 0) {
		LOG_ERR("Write command failed! (%d)", ret);
		return ret;
	}
#endif
	return ret;
}

static int co5300_configure(const struct device *dev);

static int co5300_hw_reset(const struct device *dev)
{
	const struct co5300_config *cfg = dev->config;
	int ret;

	if (cfg->reset.port == NULL) {
		return 0;
	}

	if (!gpio_is_ready_dt(&cfg->reset)) {
		LOG_ERR("Reset GPIO device is not ready!");
		return -ENODEV;
	}

	ret = gpio_pin_configure_dt(&cfg->reset, GPIO_OUTPUT_HIGH);
	if (ret < 0) {
		LOG_ERR("Could not pull reset high! (%d)", ret);
		return ret;
	}
	k_msleep(5);
	ret = gpio_pin_set_dt(&cfg->reset, 0);
	if (ret < 0) {
		LOG_ERR("Could not pull reset low! (%d)", ret);
		return ret;
	}
	k_msleep(20);
	ret = gpio_pin_set_dt(&cfg->reset, 1);
	if (ret < 0) {
		LOG_ERR("Could not toggle reset pin from low to high! (%d)", ret);
		return ret;
	}
	k_msleep(150);

	return 0;
}

static int co5300_blanking_on(const struct device *dev)
{
	struct co5300_data *data = dev->data;

	if (data->blanked) {
		return 0;
	}

	int ret = co5300_dcs_write(dev, MIPI_DCS_SET_DISPLAY_OFF, NULL, 0);

	if (ret < 0) {
		return ret;
	}

#if (DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(chipone_co5300, mipi_dsi))
	/*
	 * Drop the retained MIPI-DSI runtime get from init so the host can
	 * deep-sleep (VDD18 off). Pair with blanking_off's get + panel re-init.
	 */
	const struct co5300_config *cfg = dev->config;

	(void)pm_device_runtime_put(cfg->mipi_dsi);
#endif
	co5300_unlock_deep_sleep(data);
	data->blanked = true;
	return 0;
}

static int co5300_blanking_off(const struct device *dev)
{
	struct co5300_data *data = dev->data;
	int ret;

	if (!data->blanked) {
		ret = co5300_dcs_write(dev, MIPI_DCS_SET_DISPLAY_ON, NULL, 0);
		return MIN(ret, 0);
	}

	/*
	 * blanking_on may have released DSI and unlocked suspend-to-ram, so
	 * DISP/VDD18 can be gone. Leave blanked set until restore succeeds so a
	 * failed unblank can be retried instead of skipping re-init.
	 */
	co5300_lock_deep_sleep(data);
#if (DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(chipone_co5300, mipi_dsi))
	const struct co5300_config *cfg = dev->config;

	/* Resume DSI/DC and re-apply NemaDC config from attach(). */
	ret = pm_device_runtime_get(cfg->mipi_dsi);
	if (ret < 0) {
		LOG_ERR("MIPI-DSI runtime get failed! (%d)", ret);
		co5300_unlock_deep_sleep(data);
		return ret;
	}
#endif

	ret = co5300_hw_reset(dev);
	if (ret) {
#if (DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(chipone_co5300, mipi_dsi))
		(void)pm_device_runtime_put(cfg->mipi_dsi);
#endif
		co5300_unlock_deep_sleep(data);
		return ret;
	}

	ret = co5300_configure(dev);
	if (ret) {
		LOG_ERR("Panel re-init after blanking failed! (%d)", ret);
#if (DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(chipone_co5300, mipi_dsi))
		(void)pm_device_runtime_put(cfg->mipi_dsi);
#endif
		co5300_unlock_deep_sleep(data);
		return ret;
	}

	data->blanked = false;
	return 0;
}

static int co5300_write(const struct device *dev, uint16_t x, uint16_t y,
			const struct display_buffer_descriptor *desc, const void *buf)
{
	const struct co5300_config *config = dev->config;
	struct co5300_data *data = dev->data;
	uint16_t col_start = x + config->x_offset;
	uint16_t row_start = y + config->y_offset;
	uint8_t cmd[4];

#if (DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(chipone_co5300, mipi_dsi))
	const struct co5300_config *cfg = dev->config;

	(void)pm_device_runtime_get(cfg->mipi_dsi);
#endif

	if (data->xstart != x || data->width != desc->width) {
		data->xstart = x;
		data->width = desc->width;

		cmd[0] = col_start >> 8U;
		cmd[1] = col_start & 0xFFU;
		cmd[2] = (col_start + data->width - 1) >> 8U;
		cmd[3] = (col_start + data->width - 1) & 0xFFU;
		co5300_dcs_write(dev, MIPI_DCS_SET_COLUMN_ADDRESS, cmd, 4);
	}
	if (data->ystart != y || data->height != desc->height) {
		data->ystart = y;
		data->height = desc->height;

		cmd[0] = row_start >> 8U;
		cmd[1] = row_start & 0xFFU;
		cmd[2] = (row_start + data->height - 1) >> 8U;
		cmd[3] = (row_start + data->height - 1) & 0xFFU;
		co5300_dcs_write(dev, MIPI_DCS_SET_PAGE_ADDRESS, cmd, 4);
	}

	co5300_dcs_write(dev, MIPI_DCS_WRITE_MEMORY_START, buf, desc->buf_size);

#if (DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(chipone_co5300, mipi_dsi))
	(void)pm_device_runtime_put(cfg->mipi_dsi);
#endif

	return 0;
}

static int co5300_set_brightness(const struct device *dev, uint8_t brightness)
{
	uint8_t cmd[4];

	cmd[0] = MIPI_DCS_SET_DISPLAY_BRIGHTNESS;
	cmd[1] = brightness;
	co5300_generic_write(dev, cmd, 2);
	return 0;
}

static void co5300_get_capabilities(const struct device *dev,
				    struct display_capabilities *capabilities)
{
	const struct co5300_config *config = dev->config;

	memset(capabilities, 0, sizeof(struct display_capabilities));
	capabilities->x_resolution = DT_INST_PROP_OR(0, width, 0);
	capabilities->y_resolution = DT_INST_PROP_OR(0, height, 0);
	capabilities->supported_pixel_formats = PIXEL_FORMAT_RGB_888 | PIXEL_FORMAT_RGB_565;
#if DT_INST_NODE_HAS_PROP(0, pixel_format)
#if DT_INST_PROP(0, pixel_format) == PANEL_PIXEL_FORMAT_RGB_888
	capabilities->current_pixel_format = PIXEL_FORMAT_RGB_888;
#elif DT_INST_PROP(0, pixel_format) == PANEL_PIXEL_FORMAT_RGB_565
	capabilities->current_pixel_format = PIXEL_FORMAT_RGB_565;
#endif
#endif
	capabilities->current_orientation = config->rotation;
	capabilities->screen_info = SCREEN_INFO_MONO_VTILED;
}

static DEVICE_API(display, co5300_api) = {
	.blanking_on = co5300_blanking_on,
	.blanking_off = co5300_blanking_off,
	.write = co5300_write,
	.set_brightness = co5300_set_brightness,
	.get_capabilities = co5300_get_capabilities,
};

static int co5300_configure(const struct device *dev)
{
	const struct co5300_config *config = dev->config;
	struct co5300_data *data = dev->data;
	uint8_t cmd[4];
	int ret;

	cmd[0] = MIPI_DCS_SET_DISPLAY_BRIGHTNESS;
	cmd[1] = 0xff;
	ret = co5300_generic_write(dev, cmd, 2);
	if (ret < 0) {
		return ret;
	}

#if DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(chipone_co5300, spi)

	const int MIPI_set_dspi_mode = 0xc4;

	cmd[0] = MIPI_set_dspi_mode;
#if DT_INST_NODE_HAS_PROP(0, data_lines)
#if DT_INST_PROP(0, data_lines) == 2
	cmd[1] = 0xA1;
#else
	cmd[1] = 0x80;
#endif
#endif
	ret = co5300_generic_write(dev, cmd, 2);
	if (ret < 0) {
		return ret;
	}

	const int MIPI_set_wr_display_ctrl = 0x53;

	cmd[0] = MIPI_set_wr_display_ctrl;
	cmd[1] = 0x20;
	ret = co5300_generic_write(dev, cmd, 2);
	if (ret < 0) {
		return ret;
	}
#endif

#if DT_INST_NODE_HAS_PROP(0, pixel_format)
#if DT_INST_PROP(0, pixel_format) == PANEL_PIXEL_FORMAT_RGB_888
	cmd[0] = MIPI_DCS_PIXEL_FORMAT_24BIT;
#elif DT_INST_PROP(0, pixel_format) == PANEL_PIXEL_FORMAT_RGB_565
	cmd[0] = MIPI_DCS_PIXEL_FORMAT_16BIT;
#endif
#endif
	ret = co5300_dcs_write(dev, MIPI_DCS_SET_PIXEL_FORMAT, cmd, 1);
	if (ret < 0) {
		return ret;
	}

	const int MIPI_set_hsifopctr = 0x0A;

	const int MIPI_set_cmd_page = 0xFE;

	cmd[0] = MIPI_set_cmd_page;
	cmd[1] = 0x01;
	ret = co5300_generic_write(dev, cmd, 2);
	if (ret < 0) {
		return ret;
	}

	cmd[0] = MIPI_set_hsifopctr;
	cmd[1] = 0xF8;
	ret = co5300_generic_write(dev, cmd, 2);
	if (ret < 0) {
		return ret;
	}

	cmd[0] = MIPI_set_cmd_page;
	cmd[1] = 0x00;
	ret = co5300_generic_write(dev, cmd, 2);
	if (ret < 0) {
		return ret;
	}

	cmd[0] = 0x00;
	ret = co5300_dcs_write(dev, MIPI_DCS_SET_ADDRESS_MODE, cmd, 1);
	if (ret < 0) {
		return ret;
	}

	cmd[0] = MIPI_set_cmd_page;
	cmd[1] = 0x20;
	ret = co5300_generic_write(dev, cmd, 2);
	if (ret < 0) {
		return ret;
	}

	cmd[0] = 0xF4;
	cmd[1] = 0x5A;
	ret = co5300_generic_write(dev, cmd, 2);
	if (ret < 0) {
		return ret;
	}

	cmd[0] = 0xF5;
	cmd[1] = 0x59;
	ret = co5300_generic_write(dev, cmd, 2);
	if (ret < 0) {
		return ret;
	}

	cmd[0] = MIPI_set_cmd_page;
	cmd[1] = 0x80;
	ret = co5300_generic_write(dev, cmd, 2);
	if (ret < 0) {
		return ret;
	}

	cmd[0] = 0x00;
	cmd[1] = 0xF8;
	ret = co5300_generic_write(dev, cmd, 2);
	if (ret < 0) {
		return ret;
	}

	cmd[0] = MIPI_set_cmd_page;
	cmd[1] = 0x00;
	ret = co5300_generic_write(dev, cmd, 2);
	if (ret < 0) {
		return ret;
	}

	ret = co5300_dcs_write(dev, MIPI_DCS_EXIT_SLEEP_MODE, cmd, 0);
	if (ret < 0) {
		return ret;
	}

	ret = co5300_dcs_write(dev, MIPI_DCS_SET_DISPLAY_ON, cmd, 0);
	if (ret < 0) {
		return ret;
	}

	cmd[0] = 0x02;
	ret = co5300_dcs_write(dev, MIPI_DCS_SET_TEAR_ON, cmd, 1);
	if (ret < 0) {
		return ret;
	}

	data->xstart = 0;
	data->width = DT_INST_PROP_OR(0, width, 0);

	cmd[0] = config->x_offset >> 8U;
	cmd[1] = config->x_offset & 0xFFU;
	cmd[2] = (config->x_offset + data->width - 1) >> 8U;
	cmd[3] = (config->x_offset + data->width - 1) & 0xFFU;
	ret = co5300_dcs_write(dev, MIPI_DCS_SET_COLUMN_ADDRESS, cmd, 4);
	if (ret < 0) {
		return ret;
	}

	data->ystart = 0;
	data->height = DT_INST_PROP_OR(0, height, 0);

	cmd[0] = config->y_offset >> 8U;
	cmd[1] = config->y_offset & 0xFFU;
	cmd[2] = (config->y_offset + data->height - 1) >> 8U;
	cmd[3] = (config->y_offset + data->height - 1) & 0xFFU;
	ret = co5300_dcs_write(dev, MIPI_DCS_SET_PAGE_ADDRESS, cmd, 4);
	if (ret < 0) {
		return ret;
	}

	return 0;
}

static int co5300_init(const struct device *dev)
{
	int ret;

	LOG_DBG("%s", __func__);
	ret = co5300_hw_reset(dev);
	if (ret) {
		return ret;
	}
#if (DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(chipone_co5300, mipi_dsi))
	const struct co5300_config *cfg = dev->config;

	(void)pm_device_runtime_get(cfg->mipi_dsi);
	/* attach to MIPI-DSI host */
	ret = mipi_dsi_attach(cfg->mipi_dsi, cfg->channel, &cfg->device);
	if (ret < 0) {
		LOG_ERR("MIPI-DSI attach failed! (%d)", ret);
		return ret;
	}
#endif
	ret = co5300_configure(dev);
	if (ret) {
		LOG_ERR("DSI init sequence failed! (%d)", ret);
#if (DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(chipone_co5300, mipi_dsi))
		(void)pm_device_runtime_put(cfg->mipi_dsi);
#endif
		return ret;
	}

	/*
	 * Retain the MIPI-DSI runtime reference taken above so idle runtime PM
	 * cannot deep-sleep the host (VDD18 off) while the panel is programmed.
	 * blanking_on releases that reference; blanking_off gets it back and
	 * re-inits the panel. Also block suspend-to-ram while visible.
	 */
	co5300_lock_deep_sleep(dev->data);
	return 0;
}

#if DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(chipone_co5300, mipi_dsi)
#define CO5300_DEVICE DT_NODELABEL(chipone_co5300)

/* mapping pixel-format to pixfmt */
#define CO5300_GET_PIXFMT(node_id)                                                                 \
	(DT_NODE_HAS_PROP(node_id, pixel_format)                                                   \
		 ? (DT_PROP(node_id, pixel_format) == PANEL_PIXEL_FORMAT_RGB_888                   \
			    ? MIPI_DSI_PIXFMT_RGB888                                               \
		    : DT_PROP(node_id, pixel_format) == PANEL_PIXEL_FORMAT_RGB_565                 \
			    ? MIPI_DSI_PIXFMT_RGB565                                               \
			    : MIPI_DSI_PIXFMT_RGB888)                                              \
		 : MIPI_DSI_PIXFMT_RGB888)

#define CO5300_DEFINE(node_id)                                                                     \
	static const struct co5300_config co5300_config_##node_id = {                              \
		.mipi_dsi = DEVICE_DT_GET(DT_BUS(node_id)),                                        \
		.channel = 0,                                                                      \
		.reset = GPIO_DT_SPEC_GET_OR(node_id, reset_gpios, {0}),                           \
		.rotation = DT_PROP(node_id, rotation),                                            \
		.x_offset = DT_PROP_OR(node_id, x_offset, 0),                                      \
		.y_offset = DT_PROP_OR(node_id, y_offset, 0),                                      \
		.device =                                                                          \
			{                                                                          \
				.data_lanes = DT_PROP_BY_IDX(node_id, data_lanes, 0),              \
				.pixfmt = CO5300_GET_PIXFMT(node_id),                              \
				.mode_flags = DT_PROP_OR(node_id, mode_flags, MIPI_DSI_MODE_LPM),  \
				.timings =                                                         \
					{                                                          \
						.hactive = DT_PROP_OR(node_id, width, 0),          \
						.hfp = DT_PROP_OR(node_id, hfp, 1),                \
						.hbp = DT_PROP_OR(node_id, hbp, 1),                \
						.hsync = DT_PROP_OR(node_id, hsync, 1),            \
						.vactive = DT_PROP_OR(node_id, height, 0),         \
						.vfp = DT_PROP_OR(node_id, vfp, 1),                \
						.vbp = DT_PROP_OR(node_id, vbp, 1),                \
						.vsync = DT_PROP_OR(node_id, vsync, 1),            \
					},                                                         \
			},                                                                         \
	};                                                                                         \
	static struct co5300_data co5300_data_##node_id;                                           \
	DEVICE_DT_DEFINE(node_id, co5300_init, NULL, &co5300_data_##node_id,                       \
			 &co5300_config_##node_id, POST_KERNEL, CONFIG_DISPLAY_INIT_PRIORITY,      \
			 &co5300_api);

#elif DT_HAS_COMPAT_ON_BUS_STATUS_OKAY(chipone_co5300, spi)
#define CO5300_DEVICE DT_NODELABEL(chipone_co5300)

#define CO5300_GET_DATA_LINES(node_id)                                                             \
	(DT_NODE_HAS_PROP(node_id, data_lines)                                                     \
		 ? (DT_PROP(node_id, data_lines) == 4                                              \
			    ? SPI_LINES_QUAD                                                       \
			    : (DT_PROP(node_id, data_lines) == 2 ? SPI_LINES_DUAL                  \
								 : SPI_LINES_SINGLE))              \
		 : SPI_LINES_QUAD)

#define CO5300_DEFINE(node_id)                                                                     \
	static const struct co5300_config co5300_config_##node_id = {                              \
		.spi = SPI_DT_SPEC_GET(node_id, SPI_WORD_SET(8) | CO5300_GET_DATA_LINES(node_id)), \
		.reset = GPIO_DT_SPEC_GET_OR(node_id, reset_gpios, {0}),                           \
		.rotation = DT_PROP(node_id, rotation),                                            \
		.x_offset = DT_PROP_OR(node_id, x_offset, 0),                                      \
		.y_offset = DT_PROP_OR(node_id, y_offset, 0),                                      \
	};                                                                                         \
	static struct co5300_data co5300_data_##node_id;                                           \
	DEVICE_DT_DEFINE(node_id, co5300_init, NULL, &co5300_data_##node_id,                       \
			 &co5300_config_##node_id, POST_KERNEL, CONFIG_DISPLAY_INIT_PRIORITY,      \
			 &co5300_api);
#endif

DT_FOREACH_STATUS_OKAY(chipone_co5300, CO5300_DEFINE)
