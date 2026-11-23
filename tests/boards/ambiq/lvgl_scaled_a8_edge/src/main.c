/*
 * Copyright (c) 2026 Ambiq Micro Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/display.h>
#include <zephyr/cache.h>
#include <zephyr/sys/printk.h>
#include <zephyr/ztest.h>
#include <lvgl.h>

#define IMG_W     64
#define IMG_H     64
#define MARGIN    8
#define BAND_H    96
#define IMG_X     40
#define IMG_Y     ((BAND_H - IMG_H) / 2)
#define SCAN_PAD  4
#define SCALE_MIN 64
#define SCALE_MAX 255

enum edge {
	EDGE_LEFT,
	EDGE_TOP,
	EDGE_RIGHT,
	EDGE_BOTTOM,
	EDGE_COUNT,
};

static const char *const edge_name[EDGE_COUNT] = {"left", "top", "right", "bottom"};

static uint8_t a8_px[IMG_W * IMG_H] __aligned(32);
static lv_image_dsc_t a8_img;
static lv_obj_t *img;

static uint8_t level_at(const lv_draw_buf_t *b, int x, int y)
{
	if (x < 0 || y < 0 || x >= b->header.w || y >= b->header.h) {
		return 0;
	}

	const uint8_t *row = b->data + y * b->header.stride;

	switch (b->header.cf) {
	case LV_COLOR_FORMAT_RGB565: {
		uint16_t p = ((const uint16_t *)row)[x];

		return (uint8_t)(((p >> 11) & 0x1F) * 255 / 31);
	}
	case LV_COLOR_FORMAT_RGB888:
		return row[x * 3 + 2];
	case LV_COLOR_FORMAT_ARGB8888:
	case LV_COLOR_FORMAT_XRGB8888:
		return row[x * 4 + 2];
	default:
		return 0;
	}
}

static uint8_t edge_line(const lv_draw_buf_t *b, enum edge e)
{
	int x, y, dx = 0, dy = 0;
	int state = 0;
	uint8_t first = 0;

	switch (e) {
	case EDGE_LEFT:
		x = IMG_X - SCAN_PAD;
		y = IMG_Y + IMG_H / 2;
		dx = 1;
		break;
	case EDGE_RIGHT:
		x = IMG_X + IMG_W + SCAN_PAD - 1;
		y = IMG_Y + IMG_H / 2;
		dx = -1;
		break;
	case EDGE_TOP:
		x = IMG_X + IMG_W / 2;
		y = IMG_Y - SCAN_PAD;
		dy = 1;
		break;
	default:
		x = IMG_X + IMG_W / 2;
		y = IMG_Y + IMG_H + SCAN_PAD - 1;
		dy = -1;
		break;
	}

	for (int i = 0; i < IMG_W + 2 * SCAN_PAD; i++, x += dx, y += dy) {
		uint8_t v = level_at(b, x, y);

		if (state == 0 && v != 0) {
			first = v;
			state = 1;
		} else if (state == 1 && v == 0) {
			state = 2;
		} else if (state == 2 && v != 0) {
			return first;
		}
	}

	return 0;
}

static lv_draw_buf_t *render(void)
{
	lv_display_t *disp = lv_display_get_default();

	lv_refr_now(disp);

	lv_draw_buf_t *b = lv_display_get_buf_active(disp);

	if (b == NULL || b->data == NULL) {
		return NULL;
	}

	sys_cache_data_flush_and_invd_range(b->data, b->header.stride * b->header.h);

	return b;
}

static void *a8_edge_setup(void)
{
	const struct device *display_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_display));

	k_busy_wait(5 * USEC_PER_SEC);

	zassert_true(device_is_ready(display_dev), "display not ready");

	for (int y = 0; y < IMG_H; y++) {
		for (int x = 0; x < IMG_W; x++) {
			bool inner = x >= MARGIN && x < IMG_W - MARGIN && y >= MARGIN &&
				     y < IMG_H - MARGIN;

			a8_px[y * IMG_W + x] = inner ? 0xFF : 0x00;
		}
	}
	sys_cache_data_flush_range(a8_px, sizeof(a8_px));

	a8_img.header.magic = LV_IMAGE_HEADER_MAGIC;
	a8_img.header.cf = LV_COLOR_FORMAT_A8;
	a8_img.header.w = IMG_W;
	a8_img.header.h = IMG_H;
	a8_img.header.stride = IMG_W;
	a8_img.data_size = sizeof(a8_px);
	a8_img.data = a8_px;

	lv_obj_t *scr = lv_screen_active();

	lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
	lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
	lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

	img = lv_image_create(scr);
	lv_image_set_src(img, &a8_img);
	lv_obj_set_style_image_recolor(img, lv_color_white(), 0);
	lv_obj_set_style_image_recolor_opa(img, LV_OPA_COVER, 0);
	lv_obj_set_pos(img, IMG_X, IMG_Y);

	display_blanking_off(display_dev);

	return NULL;
}

ZTEST(lvgl_scaled_a8_edge, test_no_edge_line)
{
	int fails[EDGE_COUNT] = {0};
	int failed_scales = 0;

	for (int s = SCALE_MIN; s <= SCALE_MAX; s++) {
		uint8_t line[EDGE_COUNT];
		bool any = false;

		lv_image_set_scale(img, s);

		lv_draw_buf_t *b = render();

		zassert_not_null(b, "no display draw buffer");

		for (int e = 0; e < EDGE_COUNT; e++) {
			line[e] = edge_line(b, e);
			if (line[e] != 0) {
				fails[e]++;
				any = true;
			}
		}

		if (!any) {
			continue;
		}

		failed_scales++;

		char msg[96];
		int len = snprintf(msg, sizeof(msg), "scale %3d: line", s);

		for (int e = 0; e < EDGE_COUNT && len < (int)sizeof(msg); e++) {
			if (line[e] != 0) {
				len += snprintf(msg + len, sizeof(msg) - len, " %s=%u",
						edge_name[e], line[e]);
			}
		}
		printk("%s\n", msg);
	}

	printk("%d of %d scales show a line (left %d, top %d, right %d, bottom %d)\n",
	       failed_scales, SCALE_MAX - SCALE_MIN + 1, fails[EDGE_LEFT], fails[EDGE_TOP],
	       fails[EDGE_RIGHT], fails[EDGE_BOTTOM]);

	zassert_equal(failed_scales, 0, "%d of %d scales draw a line at the image edge",
		      failed_scales, SCALE_MAX - SCALE_MIN + 1);
}

ZTEST_SUITE(lvgl_scaled_a8_edge, NULL, a8_edge_setup, NULL, NULL, NULL);
