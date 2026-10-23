/*
 * Copyright (c) 2026 Ambiq Micro Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "nemagfx_watchface.h"
#include "render_task.h"

#include <zephyr/logging/log.h>

#include "0.l8.h"
#include "1.rgba.h"
#include "2.rgba.h"
#include "3.rgba.h"
#include "blowing.h"
#include "climate.h"
#include "day.h"

LOG_MODULE_REGISTER(watchface_render, LOG_LEVEL_INF);

#define PIVOT_HOUR_X (-11)
#define PIVOT_HOUR_Y (-140)
#define PIVOT_MIN_X  (-14)
#define PIVOT_MIN_Y  (-139)
#define PIVOT_SEC_X  (-9)
#define PIVOT_SEC_Y  (-148)

#define ICON_WIDTH  100
#define ICON_HEIGHT 100
#define ICON_POS_X  ((FB_RESX - ICON_WIDTH) / 2)
#define ICON_POS_Y  (FB_RESY - ICON_HEIGHT - 50)

static img_obj_t g_s_watchface = {{0}, 390, 390, -1, 0, NEMA_L8, NEMA_FILTER_BL};
static img_obj_t g_s_hourhand = {{0}, 22, 104, -1, 0, NEMA_RGBA8888, NEMA_FILTER_BL};
static img_obj_t g_s_minute_hand = {{0}, 28, 153, -1, 0, NEMA_RGBA8888, NEMA_FILTER_BL};
static img_obj_t g_s_second_hand = {{0}, 18, 219, -1, 0, NEMA_RGBA8888, NEMA_FILTER_BL};

static const unsigned char *icon_to_draw = blowing;
static const unsigned char *icon_array[3] = {blowing, climate, day};

img_obj_t g_s_framebuffer = {
	.bo = {0},
	.w = FB_RESX,
	.h = FB_RESY,
	.stride = -1,
	.color = 0,
	.format = FB_COLOR_FORMAT,
	.sampling_mode = 0,
};

static struct k_timer icon_timer;

static int framebuffer_create(img_obj_t *image)
{
	uint32_t size = nema_texture_size(image->format, 0, image->w, image->h);

	image->bo = nema_buffer_create_pool(NEMA_MEM_POOL_FB, size);
	if (image->bo.base_virt == NULL) {
		return -1;
	}

	return 0;
}

static int texture_load(img_obj_t *image, const unsigned char *ptr)
{
	uint32_t size = nema_texture_size(image->format, 0, image->w, image->h);

	image->bo = nema_buffer_create_pool(NEMA_MEM_POOL_ASSETS, size);
	if (image->bo.base_virt == NULL) {
		return -1;
	}

	nema_memcpy(image->bo.base_virt, (void *)ptr, size);
	return 0;
}

static void draw_hand(img_obj_t *img, float x0, float y0, float angle, int cx, int cy)
{
	float x1 = x0 + img->w;
	float y1 = y0;
	float x2 = x0 + img->w;
	float y2 = y0 + img->h;
	float x3 = x0;
	float y3 = y0 + img->h;

	nema_matrix3x3_t m;

	nema_mat3x3_load_identity(m);
	nema_mat3x3_rotate(m, -angle);
	nema_mat3x3_translate(m, cx, cy);

	nema_mat3x3_mul_vec(m, &x0, &y0);
	nema_mat3x3_mul_vec(m, &x1, &y1);
	nema_mat3x3_mul_vec(m, &x2, &y2);
	nema_mat3x3_mul_vec(m, &x3, &y3);

	nema_bind_src_tex(img->bo.base_phys, img->w, img->h, img->format, img->stride,
			  NEMA_FILTER_BL);
	nema_blit_quad_fit(x0, y0, x1, y1, x2, y2, x3, y3);
}

static void draw_vg_icon(const uint8_t *icon)
{
	uint32_t svg_width;
	uint32_t svg_height;
	float scale_x;
	float scale_y;
	nema_matrix3x3_t matrix;

	nema_vg_get_tsvg_resolution(icon, &svg_width, &svg_height);

	scale_x = ICON_WIDTH / (float)svg_width;
	scale_y = ICON_HEIGHT / (float)svg_height;

	nema_mat3x3_load_identity(matrix);
	nema_mat3x3_scale(matrix, scale_x, scale_y);
	nema_mat3x3_translate(matrix, ICON_POS_X, ICON_POS_Y);
	nema_vg_set_global_matrix(matrix);

	nema_vg_set_blend(NEMA_BL_SIMPLE);
	nema_vg_draw_tsvg(icon);
	nema_vg_reset_global_matrix();
}

static void draw_watch(nema_img_obj_t *fb, nema_cmdlist_t *cl, float sec)
{
	float angle;

	nema_cl_rewind(cl);
	nema_cl_bind_circular(cl);

	nema_bind_dst_tex(fb->bo.base_phys, fb->w, fb->h, fb->format, fb->stride);
	nema_set_clip(0, 0, fb->w, fb->h);

	nema_bind_src_tex(g_s_watchface.bo.base_phys, g_s_watchface.w, g_s_watchface.h,
			  g_s_watchface.format, g_s_watchface.stride, 0);

	nema_set_blend_blit(NEMA_BLOP_MODULATE_RGB | NEMA_BL_SRC);
	nema_set_const_color(0x80ffa0a0);
	nema_blit_rect_fit(0, 0, fb->w, fb->h);

	draw_vg_icon(icon_to_draw);

	nema_set_blend_blit(NEMA_BL_SIMPLE);

	angle = sec / 3600.f / 12.f * 360.f;
	draw_hand(&g_s_hourhand, PIVOT_HOUR_X, PIVOT_HOUR_Y, -angle, fb->w / 2, fb->h / 2);

	angle = sec / 60.f / 60.f * 360.f;
	draw_hand(&g_s_minute_hand, PIVOT_MIN_X, PIVOT_MIN_Y, -angle, fb->w / 2, fb->h / 2);

	angle = sec / 60.f * 360.f;
	draw_hand(&g_s_second_hand, PIVOT_SEC_X, PIVOT_SEC_Y, -angle, fb->w / 2, fb->h / 2);

	nema_cl_submit(cl);
}

static void icon_change(struct k_timer *timer)
{
	static uint32_t count;

	ARG_UNUSED(timer);

	icon_to_draw = icon_array[count];
	count++;
	if (count >= 3U) {
		count = 0;
	}
}

void render_task(void *p1, void *p2, void *p3)
{
	nema_cmdlist_t cl;
	int ret;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	/* Power up GPU for initialization (AmbiqSuite: nemagfx_power_control WAKE). */
	nemagfx_power_control(AM_HAL_SYSCTRL_WAKE, false);

	ret = nema_init();
	if (ret != 0) {
		LOG_ERR("nema_init failed: %d", ret);
		return;
	}

	nema_vg_init(FB_RESX, FB_RESY);

	/* Power down GPU until the first frame. */
	nemagfx_power_control(AM_HAL_SYSCTRL_DEEPSLEEP, true);

	cl = nema_cl_create_sized(4 * 1024);

	if (texture_load(&g_s_watchface, __0_l8) != 0 ||
	    texture_load(&g_s_hourhand, __1_rgba) != 0 ||
	    texture_load(&g_s_minute_hand, __2_rgba) != 0 ||
	    texture_load(&g_s_second_hand, __3_rgba) != 0) {
		LOG_ERR("Failed to load textures");
		return;
	}

	if (framebuffer_create(&g_s_framebuffer) != 0) {
		LOG_ERR("Failed to create framebuffer");
		return;
	}

	k_timer_init(&icon_timer, icon_change, NULL);
	k_timer_start(&icon_timer, K_MSEC(WATCHFACE_FRAME_PERIOD_MS),
		      K_MSEC(WATCHFACE_FRAME_PERIOD_MS));

	bool first_frame = true;

	while (1) {
		k_sem_take(&g_sem_display_end, K_FOREVER);

		/*
		 * After the first frame, sleep while GPU is already off so the
		 * CPU can enter suspend-to-idle for most of the frame period.
		 * Skip the delay on the first frame so the panel lights quickly.
		 */
		if (!first_frame) {
			k_msleep(WATCHFACE_FRAME_PERIOD_MS);
		}
		first_frame = false;

		nemagfx_power_control(AM_HAL_SYSCTRL_WAKE, true);

		draw_watch(&g_s_framebuffer, &cl, nema_get_time());
		nema_cl_wait(&cl);

		nemagfx_power_control(AM_HAL_SYSCTRL_DEEPSLEEP, true);

		k_sem_give(&g_sem_display_start);
	}
}
