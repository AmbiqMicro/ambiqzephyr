/*
 * Copyright (c) 2026 Ambiq Micro Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>

#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>

#define LEGACY_IOS    DT_NODE_HAS_COMPAT(DT_NODELABEL(peripheral_spi), ambiq_spid)
#define TRANSFER_SIZE 64
#define WRITE_LRAM    0x80
#define READ_FIFO     0x7f
#define WRITE_FIFO    0xff
#define PAIRED        DT_NODE_HAS_PROP(DT_NODELABEL(peripheral_spi), rx_channel)

static const struct spi_dt_spec controller =
	SPI_DT_SPEC_GET(DT_NODELABEL(controller_spi), SPI_WORD_SET(8) | SPI_TRANSFER_MSB);
static const struct device *peripheral = DEVICE_DT_GET(DT_NODELABEL(peripheral_spi));
static const struct spi_config peripheral_config = {
	.operation = SPI_OP_MODE_PERIPHERAL | SPI_WORD_SET(8) | SPI_TRANSFER_MSB,
};

static uint8_t controller_tx[TRANSFER_SIZE];
static uint8_t controller_rx[TRANSFER_SIZE];
static uint8_t peripheral_tx[TRANSFER_SIZE];
static uint8_t peripheral_rx[TRANSFER_SIZE];
static uint8_t frame_tx[TRANSFER_SIZE + 1];
static uint8_t frame_rx[TRANSFER_SIZE + 1];
static const struct spi_buf peripheral_tx_buf = {.buf = peripheral_tx,
						 .len = sizeof(peripheral_tx)};
static const struct spi_buf peripheral_rx_buf = {.buf = peripheral_rx,
						 .len = sizeof(peripheral_rx)};
static const struct spi_buf_set peripheral_tx_set = {.buffers = &peripheral_tx_buf, .count = 1};
static const struct spi_buf_set peripheral_rx_set = {.buffers = &peripheral_rx_buf, .count = 1};
static struct k_work peripheral_work;
static K_SEM_DEFINE(peripheral_done, 0, 1);
static bool transmit;
static bool receive;
static int peripheral_result;

static int controller_transfer(void)
{
	uint8_t header[] = {transmit || PAIRED ? READ_FIFO : WRITE_FIFO, TRANSFER_SIZE};
	struct spi_buf tx[] = {
		{.buf = header, .len = LEGACY_IOS && receive ? sizeof(header) : 1},
		{.buf = receive ? controller_tx : NULL, .len = TRANSFER_SIZE},
	};
	struct spi_buf rx[] = {
		{.buf = NULL, .len = 1},
		{.buf = controller_rx, .len = TRANSFER_SIZE},
	};
	struct spi_buf_set tx_set = {.buffers = tx, .count = ARRAY_SIZE(tx)};
	struct spi_buf_set rx_set = {.buffers = rx, .count = ARRAY_SIZE(rx)};

	if (LEGACY_IOS && receive) {
		/* Legacy IOS expects the payload length at LRAM offset 0. */
		header[0] = WRITE_LRAM;
	}

	if (transmit && receive) {
		struct spi_buf full_tx = {.buf = frame_tx, .len = sizeof(frame_tx)};
		struct spi_buf full_rx = {.buf = frame_rx, .len = sizeof(frame_rx)};
		struct spi_buf_set full_tx_set = {.buffers = &full_tx, .count = 1};
		struct spi_buf_set full_rx_set = {.buffers = &full_rx, .count = 1};
		int ret;

		frame_tx[0] = header[0];
		memcpy(frame_tx + 1, controller_tx, TRANSFER_SIZE);
		ret = spi_transceive_dt(&controller, &full_tx_set, &full_rx_set);
		if (!ret) {
			memcpy(controller_rx, frame_rx + 1, TRANSFER_SIZE);
		}
		return ret;
	}
	return spi_transceive_dt(&controller, &tx_set, transmit ? &rx_set : NULL);
}

static void peripheral_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	peripheral_result =
		spi_transceive(peripheral, &peripheral_config, transmit ? &peripheral_tx_set : NULL,
			       receive ? &peripheral_rx_set : NULL);
	k_sem_give(&peripheral_done);
}

static void peripheral_callback(const struct device *dev, int result, void *userdata)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(userdata);
	peripheral_result = result;
	k_sem_give(&peripheral_done);
}

static int exchange(bool tx_enabled, bool rx_enabled, bool asynchronous)
{
	int ret;

	transmit = tx_enabled;
	receive = rx_enabled;
	k_sem_reset(&peripheral_done);
	memset(controller_rx, 0, sizeof(controller_rx));
	memset(peripheral_rx, 0, sizeof(peripheral_rx));
	if (asynchronous) {
		ret = spi_transceive_cb(
			peripheral, &peripheral_config, transmit ? &peripheral_tx_set : NULL,
			receive ? &peripheral_rx_set : NULL, peripheral_callback, NULL);
		if (ret) {
			return ret;
		}
	} else {
		k_work_submit(&peripheral_work);
		k_sleep(K_MSEC(20));
	}
	ret = controller_transfer();
	if (ret) {
		return ret;
	}
	ret = k_sem_take(&peripheral_done, K_SECONDS(3));
	if (ret) {
		return ret;
	}
	ret = peripheral_result;
	if (ret != (receive ? TRANSFER_SIZE : 0)) {
		return ret < 0 ? ret : -EIO;
	}
	if ((receive && memcmp(peripheral_rx, controller_tx, TRANSFER_SIZE)) ||
	    (transmit && memcmp(controller_rx, peripheral_tx, TRANSFER_SIZE))) {
		return -EIO;
	}
	return 0;
}

int main(void)
{
	int ret;

	if (!spi_is_ready_dt(&controller) || !device_is_ready(peripheral)) {
		printk("SPI device not ready\n");
		return -ENODEV;
	}
	for (size_t i = 0; i < TRANSFER_SIZE; i++) {
		controller_tx[i] = i;
		peripheral_tx[i] = i ^ 0xa7;
	}
	k_work_init(&peripheral_work, peripheral_work_handler);
	for (int asynchronous = 0; asynchronous < (LEGACY_IOS ? 1 : 2); asynchronous++) {
		const char *mode = asynchronous ? "async" : "sync";

		ret = exchange(false, true, asynchronous);
		if (ret) {
			printk("Peripheral RX %s failed: %d\n", mode, ret);
			return ret;
		}
		printk("Peripheral RX %s passed\n", mode);
		if (IS_ENABLED(CONFIG_SAMPLE_SPI_RECEIVE_ONLY)) {
			continue;
		}
		ret = exchange(true, false, asynchronous);
		if (ret) {
			printk("Peripheral TX %s failed: %d\n", mode, ret);
			return ret;
		}
		printk("Peripheral TX %s passed\n", mode);
		if (PAIRED) {
			ret = exchange(true, true, asynchronous);
			if (ret) {
				printk("Peripheral full duplex %s failed: %d\n", mode, ret);
				return ret;
			}
			printk("Peripheral full duplex %s passed\n", mode);
		}
	}
	printk("SPI peripheral sample passed\n");
	return 0;
}
