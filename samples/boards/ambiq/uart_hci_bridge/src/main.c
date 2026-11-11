/*
 * Copyright (c) 2026 Ambiq Micro Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * UART HCI bridge for Ambiq Direct Test Mode (DTM).
 * Host UART (H:4 @ 115200, no HW flow control) <-> zephyr,bt-hci
 * (RSS IPC on 510L/330P, EM9305 SPI on apollo510b_evb).
 *
 * Based on samples/bluetooth/hci_uart, with Ambiq bt_hci_setup() under
 * CONFIG_BT_HCI_RAW.
 */

#include <errno.h>
#include <stddef.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/bluetooth.h>
#include <zephyr/logging/log.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/buf.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/hci_raw.h>

#define LOG_MODULE_NAME uart_hci_bridge
LOG_MODULE_REGISTER(LOG_MODULE_NAME);

static const struct device *const hci_uart_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_bt_c2h_uart));
static const struct device *const bt_hci_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_bt_hci));

static K_THREAD_STACK_DEFINE(tx_thread_stack, CONFIG_BT_HCI_TX_STACK_SIZE);
static struct k_thread tx_thread_data;
static K_FIFO_DEFINE(tx_queue);
static K_FIFO_DEFINE(uart_tx_queue);
static K_FIFO_DEFINE(rx_queue);

#define H4_CMD 0x01
#define H4_ACL 0x02
#define H4_SCO 0x03
#define H4_EVT 0x04
#define H4_ISO 0x05

#define ST_IDLE    0
#define ST_HDR     1
#define ST_PAYLOAD 2
#define ST_DISCARD 3

#define H4_DISCARD_LEN 33

static int h4_read(const struct device *uart, uint8_t *buf, size_t len)
{
	return uart_fifo_read(uart, buf, len);
}

static bool valid_type(uint8_t type)
{
	return (type == H4_CMD) || (type == H4_ACL) || (type == H4_ISO);
}

static uint32_t get_len(const uint8_t *hdr_buf, uint8_t type)
{
	switch (type) {
	case H4_CMD:
		return ((const struct bt_hci_cmd_hdr *)hdr_buf)->param_len;
	case H4_ISO:
		return bt_iso_hdr_len(
			sys_le16_to_cpu(((const struct bt_hci_iso_hdr *)hdr_buf)->len));
	case H4_ACL:
		return sys_le16_to_cpu(((const struct bt_hci_acl_hdr *)hdr_buf)->len);
	default:
		return 0;
	}
}

static int hdr_len(uint8_t type)
{
	switch (type) {
	case H4_CMD:
		return sizeof(struct bt_hci_cmd_hdr);
	case H4_ISO:
		return sizeof(struct bt_hci_iso_hdr);
	case H4_ACL:
		return sizeof(struct bt_hci_acl_hdr);
	default:
		return 0;
	}
}

static void rx_isr(void)
{
	static struct net_buf *buf;
	static int remaining;
	static uint8_t state;
	static uint8_t type;
	static uint8_t hdr_buf[MAX(sizeof(struct bt_hci_cmd_hdr), sizeof(struct bt_hci_acl_hdr))];
	int read;

	do {
		switch (state) {
		case ST_IDLE:
			read = h4_read(hci_uart_dev, &type, sizeof(type));
			if (read) {
				if (valid_type(type)) {
					remaining = hdr_len(type);
					state = ST_HDR;
				} else {
					LOG_WRN("Unknown H4 type %u", type);
				}
			}
			break;
		case ST_HDR:
			read = h4_read(hci_uart_dev, &hdr_buf[hdr_len(type) - remaining],
				       remaining);
			remaining -= read;
			if (remaining == 0) {
				buf = bt_buf_get_tx(bt_buf_type_from_h4(type, BT_BUF_OUT),
						    K_NO_WAIT, NULL, 0);
				if (!buf) {
					LOG_ERR("No TX buffers");
					state = ST_IDLE;
					return;
				}

				remaining = get_len(hdr_buf, type);
				net_buf_add_mem(buf, hdr_buf, hdr_len(type));
				if (remaining > net_buf_tailroom(buf)) {
					LOG_ERR("Not enough space in buffer");
					net_buf_unref(buf);
					state = ST_DISCARD;
				} else if (remaining == 0) {
					/* HCI_Reset and other zero-param commands */
					LOG_DBG("H4 RX type=0x%02x len=%u", type, buf->len);
					k_fifo_put(&tx_queue, buf);
					buf = NULL;
					state = ST_IDLE;
				} else {
					state = ST_PAYLOAD;
				}
			}
			break;
		case ST_PAYLOAD:
			read = h4_read(hci_uart_dev, net_buf_tail(buf), remaining);
			buf->len += read;
			remaining -= read;
			if (remaining == 0) {
				LOG_DBG("H4 RX type=0x%02x len=%u", type, buf->len);
				k_fifo_put(&tx_queue, buf);
				buf = NULL;
				state = ST_IDLE;
			}
			break;
		case ST_DISCARD: {
			uint8_t discard[H4_DISCARD_LEN];
			size_t to_read = MIN(remaining, sizeof(discard));

			read = h4_read(hci_uart_dev, discard, to_read);
			remaining -= read;
			if (remaining == 0) {
				state = ST_IDLE;
			}
			break;
		}
		default:
			read = 0;
			break;
		}
	} while (read);
}

static void tx_isr(void)
{
	static struct net_buf *buf;
	int len;

	if (!buf) {
		buf = k_fifo_get(&uart_tx_queue, K_NO_WAIT);
		if (!buf) {
			uart_irq_tx_disable(hci_uart_dev);
			return;
		}
	}

	len = uart_fifo_fill(hci_uart_dev, buf->data, buf->len);
	net_buf_pull(buf, len);
	if (!buf->len) {
		net_buf_unref(buf);
		buf = NULL;
	}
}

static void bt_uart_isr(const struct device *unused, void *user_data)
{
	ARG_UNUSED(unused);
	ARG_UNUSED(user_data);

	while (uart_irq_update(hci_uart_dev) && uart_irq_is_pending(hci_uart_dev)) {
		if (uart_irq_tx_ready(hci_uart_dev)) {
			tx_isr();
		}
		if (uart_irq_rx_ready(hci_uart_dev)) {
			rx_isr();
		}
	}
}

static void tx_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (1) {
		struct net_buf *buf = k_fifo_get(&tx_queue, K_FOREVER);
		int err;

		LOG_INF("Host->CTRL H4 type=0x%02x len=%u", buf->data[0], buf->len);
		err = bt_send(buf);
		if (err) {
			LOG_ERR("bt_send failed (%d)", err);
			net_buf_unref(buf);
		}
		k_yield();
	}
}

static int h4_send(struct net_buf *buf)
{
	k_fifo_put(&uart_tx_queue, buf);
	uart_irq_tx_enable(hci_uart_dev);
	return 0;
}

static int hci_uart_init(void)
{
	if (!device_is_ready(hci_uart_dev)) {
		LOG_ERR("HCI UART %s is not ready", hci_uart_dev->name);
		return -ENODEV;
	}

	uart_irq_rx_disable(hci_uart_dev);
	uart_irq_tx_disable(hci_uart_dev);
	uart_irq_callback_set(hci_uart_dev, bt_uart_isr);

	return 0;
}

SYS_INIT(hci_uart_init, APPLICATION, CONFIG_KERNEL_INIT_PRIORITY_DEVICE);

static void drain_rx_queue(void)
{
	struct net_buf *buf;

	while ((buf = k_fifo_get(&rx_queue, K_NO_WAIT)) != NULL) {
		net_buf_unref(buf);
	}
}

int main(void)
{
	struct bt_hci_setup_params setup_params = {0};
	int err;

	LOG_INF("Ambiq UART HCI bridge (DTM) on %s", CONFIG_BOARD_TARGET);

	if (!device_is_ready(bt_hci_dev)) {
		LOG_ERR("BT HCI device not ready");
		return 0;
	}

	err = bt_enable_raw(&rx_queue);
	if (err) {
		LOG_ERR("bt_enable_raw failed (%d)", err);
		return 0;
	}

#if defined(CONFIG_BT_HCI_SETUP)
	err = bt_hci_setup(bt_hci_dev, &setup_params);
	if (err) {
		LOG_ERR("bt_hci_setup failed (%d)", err);
		return 0;
	}
	/* Drop any leftover bring-up events that were not consumed by setup. */
	drain_rx_queue();
#endif

	k_thread_create(&tx_thread_data, tx_thread_stack, K_THREAD_STACK_SIZEOF(tx_thread_stack),
			tx_thread, NULL, NULL, NULL, K_PRIO_COOP(7), 0, K_NO_WAIT);
	k_thread_name_set(&tx_thread_data, "HCI uart TX");

	uart_irq_rx_enable(hci_uart_dev);

	LOG_INF("UART HCI bridge ready (%s @ 115200 8N1, no HWFC)", hci_uart_dev->name);

	while (1) {
		struct net_buf *buf = k_fifo_get(&rx_queue, K_FOREVER);

		LOG_INF("CTRL->Host H4 type=0x%02x len=%u", buf->data[0], buf->len);
		err = h4_send(buf);
		if (err) {
			LOG_ERR("Failed to send to UART");
		}
	}

	return 0;
}
