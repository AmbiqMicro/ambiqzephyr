/*
 * Copyright (c) 2026 Ambiq Micro, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/ztest.h>
#include <zephyr/drivers/crc.h>
#include <zephyr/linker/section_tags.h>
#include <zephyr/sys/crc.h>
#include <soc.h>

static const struct device *const crc_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_crc));

static __dtcm_bss_section uint8_t dtcm_buf[8192] __aligned(4096);
static uint8_t ssram_buf[256] __aligned(32);

#define HAS_GAP (DTCM_END + 1U < SSRAM_BASEADDR)

static int hw_crc(uintptr_t addr, size_t len, uint32_t *result)
{
	struct crc_ctx ctx = {
		.type = CRC32_IEEE,
		.polynomial = CRC32_IEEE_POLY,
		.seed = CRC32_IEEE_INIT_VAL,
		.reversed = CRC_FLAG_REVERSE_OUTPUT | CRC_FLAG_REVERSE_INPUT,
	};
	int ret;

	zassert_equal(crc_begin(crc_dev, &ctx), 0);
	ret = crc_update(crc_dev, &ctx, (const void *)addr, len);
	if (ret != 0) {
		return ret;
	}
	zassert_equal(crc_finish(crc_dev, &ctx), 0);
	*result = ctx.result;
	return 0;
}

static void check_valid(uintptr_t addr, size_t len)
{
	uint32_t before = crc32_ieee((const uint8_t *)addr, len);
	uint32_t hw = 0;
	uint32_t after;

	zassert_equal(hw_crc(addr, len, &hw), 0, "update failed at 0x%08lx", addr);
	after = crc32_ieee((const uint8_t *)addr, len);
	zassert_equal(before, after, "memory changed at 0x%08lx", addr);
	zassert_equal(hw, before, "0x%08lx len %u: hw 0x%08x sw 0x%08x", addr,
		      (unsigned int)len, hw, before);
}

static void check_gap(uintptr_t addr, size_t len)
{
	uint32_t hw;

	zassert_equal(hw_crc(addr, len, &hw), -EINVAL, "0x%08lx len %u not rejected", addr,
		      (unsigned int)len);
	check_valid((uintptr_t)ssram_buf, sizeof(ssram_buf));
}

ZTEST(crc_tcm_gap, test_valid_dtcm_4k_boundary)
{
	for (size_t i = 0; i < sizeof(dtcm_buf); i++) {
		dtcm_buf[i] = (uint8_t)(i * 7U + 1U);
	}
	check_valid((uintptr_t)&dtcm_buf[4096 - 64], 128);
	check_valid((uintptr_t)&dtcm_buf[4096 - 60], 128);
	check_valid((uintptr_t)dtcm_buf, sizeof(dtcm_buf));
}

ZTEST(crc_tcm_gap, test_valid_ssram)
{
	for (size_t i = 0; i < sizeof(ssram_buf); i++) {
		ssram_buf[i] = (uint8_t)(i * 13U + 5U);
	}
	check_valid((uintptr_t)ssram_buf, sizeof(ssram_buf));
	check_valid((uintptr_t)&ssram_buf[4], sizeof(ssram_buf) - 8);
}

ZTEST(crc_tcm_gap, test_valid_dtcm_end_and_ssram_start)
{
	check_valid(DTCM_END + 1U - 64U, 64);
	check_valid(DTCM_END + 1U - 60U, 60);
}

ZTEST(crc_tcm_gap, test_gap_rejected)
{
	if (!HAS_GAP) {
		ztest_test_skip();
	}

	check_gap(DTCM_END + 1U - 32U, 64);
	check_gap(DTCM_END + 1U - 28U, 64);
	check_gap(DTCM_END + 1U, 64);
	check_gap(DTCM_END + 1U + 4U, 64);
	check_gap(SSRAM_BASEADDR - 32U, 64);
	check_gap(SSRAM_BASEADDR - 28U, 64);
	check_gap(DTCM_END + 1U - 32U, SSRAM_BASEADDR - (DTCM_END + 1U) + 64U);
	check_gap(DTCM_END + 1U - 28U, SSRAM_BASEADDR - (DTCM_END + 1U) + 64U);
}

ZTEST_SUITE(crc_tcm_gap, NULL, NULL, NULL, NULL, NULL);
