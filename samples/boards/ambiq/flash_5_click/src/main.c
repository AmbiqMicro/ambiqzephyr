/*
 * Copyright (c) 2026, Ambiq Micro Inc. <www.ambiq.com>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(flash_5_click, CONFIG_FLASH_LOG_LEVEL);

#define NAND_NODE  DT_COMPAT_GET_ANY_STATUS_OKAY(jedec_spi_nand)
#define PAGE_SIZE  DT_PROP(NAND_NODE, write_block_size)
#define BLOCK_SIZE DT_PROP(NAND_NODE, erase_block_size)
#define FLASH_SIZE DT_PROP(NAND_NODE, size_bytes)
#define TEST_PAGES 2

static const struct device *const nand_dev = DEVICE_DT_GET(NAND_NODE);

static uint8_t tx_buf[TEST_PAGES * PAGE_SIZE];
static uint8_t rx_buf[TEST_PAGES * PAGE_SIZE];

static off_t find_good_block(void)
{
	for (off_t offset = FLASH_SIZE - BLOCK_SIZE; offset >= 0; offset -= BLOCK_SIZE) {
		enum flash_block_status status;

		if ((flash_ex_op(nand_dev, FLASH_EX_OP_IS_BAD_BLOCK, (uintptr_t)&offset,
				 &status) == 0) &&
		    (status == FLASH_BLOCK_GOOD)) {
			return offset;
		}
	}

	return -ENOSPC;
}

static bool verify_erased(const uint8_t *buf, size_t len)
{
	for (size_t i = 0; i < len; i++) {
		if (buf[i] != 0xff) {
			LOG_ERR("Byte %zu not erased: 0x%02x", i, buf[i]);
			return false;
		}
	}
	return true;
}

static bool verify_buffers(const uint8_t *tx, const uint8_t *rx, size_t len)
{
	for (size_t i = 0; i < len; i++) {
		if (tx[i] != rx[i]) {
			LOG_ERR("Mismatch at byte %zu: wrote 0x%02x, read 0x%02x", i, tx[i],
				rx[i]);
			return false;
		}
	}
	return true;
}

int main(void)
{
	off_t offset;
	int ret;

	if (!device_is_ready(nand_dev)) {
		LOG_ERR("SPI NAND device not ready");
		return -ENODEV;
	}

	printk("Flash 5 Click sample - W25N01GV 1Gbit SPI NAND\n");
	printk("===============================================\n");

	offset = find_good_block();
	if (offset < 0) {
		LOG_ERR("No good block found");
		return -ENOSPC;
	}
	printk("Test block at 0x%08lx\n", (long)offset);

	ret = flash_erase(nand_dev, offset, BLOCK_SIZE);
	if (ret != 0) {
		LOG_ERR("Flash 5 Click Erase FAILED (err %d)", ret);
		return ret;
	}

	ret = flash_read(nand_dev, offset, rx_buf, sizeof(rx_buf));
	if ((ret != 0) || !verify_erased(rx_buf, sizeof(rx_buf))) {
		LOG_ERR("Flash 5 Click Erase verification FAILED (err %d)", ret);
		return -EIO;
	}
	printk("Flash 5 Click Erase PASSED\n");

	for (size_t i = 0; i < sizeof(tx_buf); i++) {
		tx_buf[i] = (uint8_t)(i ^ (i >> 8));
	}

	ret = flash_write(nand_dev, offset, tx_buf, sizeof(tx_buf));
	if (ret != 0) {
		LOG_ERR("Flash 5 Click Write FAILED (err %d)", ret);
		return ret;
	}
	printk("Flash 5 Click Write PASSED\n");

	memset(rx_buf, 0, sizeof(rx_buf));
	ret = flash_read(nand_dev, offset, rx_buf, sizeof(rx_buf));
	if (ret != 0) {
		LOG_ERR("Flash 5 Click Read FAILED (err %d)", ret);
		return ret;
	}

	if (!verify_buffers(tx_buf, rx_buf, sizeof(tx_buf))) {
		LOG_ERR("Flash 5 Click data verification FAILED");
		return -EIO;
	}

	printk("Flash 5 Click Read PASSED\n");
	printk("All %u bytes verified successfully.\n", (unsigned int)sizeof(tx_buf));

	(void)flash_erase(nand_dev, offset, BLOCK_SIZE);

	return 0;
}
