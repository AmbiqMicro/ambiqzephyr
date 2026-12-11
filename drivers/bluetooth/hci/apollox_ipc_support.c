/*
 * Copyright (c) 2025 Ambiq Micro Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#if defined(CONFIG_SOC_APOLLO510L) || defined(CONFIG_SOC_APOLLO330P)
#include <zephyr/kernel.h>
#endif
#include <zephyr/sys/byteorder.h>
#include <zephyr/drivers/bluetooth.h>
#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/buf.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/hci_types.h>
#if defined(CONFIG_BT_HCI_RAW)
#include <zephyr/bluetooth/hci_raw.h>
#endif
#include <zephyr/net_buf.h>
#include <string.h>

#define LOG_LEVEL CONFIG_BT_HCI_DRIVER_LOG_LEVEL
#include <zephyr/logging/log.h>

#include <am_rss_mgr.h>
#include <am_mcu_apollo.h>

#include "apollox_ipc_support.h"

LOG_MODULE_REGISTER(bt_hci_apollox_ipc_support);

#if defined(CONFIG_SOC_APOLLO510L) || defined(CONFIG_SOC_APOLLO330P)
/* CEVA/RSS Apollo330P/510L vendor-specific HCI opcodes */
#define AMBIQ_HCI_OP_VS_510L_UPDATE_NVDS       BT_OP(BT_OGF_VS, 0x0080)
#define AMBIQ_HCI_OP_VS_510L_SET_BD_ADDR       BT_OP(BT_OGF_VS, 0x0081)
#define AMBIQ_HCI_OP_VS_510L_UPDATE_LL_FEATURE BT_OP(BT_OGF_VS, 0x0082)
#define AMBIQ_HCI_OP_VS_510L_SET_TX_POWER      BT_OP(BT_OGF_VS, 0x0083)
#define AMBIQ_HCI_OP_VS_510L_GET_CON_EVT_CNT   BT_OP(BT_OGF_VS, 0x0085)
#define AMBIQ_HCI_OP_VS_510L_GET_DTM_RSSI      BT_OP(BT_OGF_VS, 0x0086)

#define AMBIQ_NVDS_CFG_PAYLOAD_LEN          240U
#define APOLLO_330P_510L_LPCLK_DRIFT_PPM    500U
#define APOLLO_330P_510L_EXT_WAKEUP_TIME_US 800U
#define APOLLO_330P_510L_OSC_WAKEUP_TIME_US 800U
#define APOLLO_330P_510L_RM_WAKEUP_TIME_US  800U
#define APOLLO_330P_510L_POST_NVDS_DELAY_MS 1U

/* NVDS parameter tags consumed by the CEVA/RSS controller firmware */
#define AMBIQ_NVDS_PARAM_ID_BD_ADDRESS       0x01
#define AMBIQ_NVDS_PARAM_ID_LPCLK_DRIFT      0x07
#define AMBIQ_NVDS_PARAM_ID_EXT_WAKEUP_TIME  0x0d
#define AMBIQ_NVDS_PARAM_ID_OSC_WAKEUP_TIME  0x0e
#define AMBIQ_NVDS_PARAM_ID_RM_WAKEUP_TIME   0x0f
#define AMBIQ_NVDS_PARAM_ID_SLEEP_ENABLE     0x11
#define AMBIQ_NVDS_PARAM_ID_TRACER_CONFIG    0x2f
#define AMBIQ_NVDS_PARAM_ID_MEM_WRITE_ENABLE 0x50
#define AMBIQ_NVDS_PARAM_ID_LE_QOS_ENABLE    0x51
#if defined(CONFIG_BT_AMBIQ_RSS_LP)
#define AMBIQ_NVDS_PARAM_ID_LP_ENABLE 0x10
#endif

#define APOLLO_330P_510L_TRACER_CONFIG 0x00080000U

static void apollo_330p_510l_nvds_add_u8(uint8_t *p, size_t *o, uint8_t param_id, uint8_t value)
{
	p[(*o)++] = param_id;
	p[(*o)++] = 0x06;
	p[(*o)++] = sizeof(value);
	p[(*o)++] = value;
}

static void apollo_330p_510l_nvds_add_le16(uint8_t *p, size_t *o, uint8_t param_id, uint16_t value)
{
	p[(*o)++] = param_id;
	p[(*o)++] = 0x06;
	p[(*o)++] = sizeof(value);
	sys_put_le16(value, &p[*o]);
	*o += sizeof(value);
}

static void apollo_330p_510l_nvds_add_le32(uint8_t *p, size_t *o, uint8_t param_id, uint32_t value)
{
	p[(*o)++] = param_id;
	p[(*o)++] = 0x06;
	p[(*o)++] = sizeof(value);
	sys_put_le32(value, &p[*o]);
	*o += sizeof(value);
}

static void apollo_330p_510l_nvds_add_addr(uint8_t *p, size_t *o, uint8_t param_id,
					   const bt_addr_t *addr)
{
	p[(*o)++] = param_id;
	p[(*o)++] = 0x06;
	p[(*o)++] = sizeof(addr->val);
	memcpy(&p[*o], addr->val, sizeof(addr->val));
	*o += sizeof(addr->val);
}

static int apollo_330p_510l_get_bd_address(const struct bt_hci_setup_params *params,
					   bt_addr_t *addr)
{
	am_hal_mcuctrl_device_t device;
	uint32_t status;

	if (!bt_addr_eq(&params->public_addr, BT_ADDR_ANY)) {
		bt_addr_copy(addr, &params->public_addr);
		return 0;
	}

	status = am_hal_mcuctrl_info_get(AM_HAL_MCUCTRL_INFO_DEVICEID, &device);
	if (status != AM_HAL_STATUS_SUCCESS) {
		LOG_ERR("Failed to read MCU device ID: 0x%08x", status);
		return -EIO;
	}

	memcpy(&addr->val[0], &device.ui32ChipID1, sizeof(device.ui32ChipID1));
	addr->val[4] = (device.ui32ChipID0 >> 8) & 0xff;
	addr->val[5] = (device.ui32ChipID0 >> 16) & 0xff;

	/*
	 * Clear U/L and I/G bits of the public address for Android compatibility.
	 */
	addr->val[5] &= 0xfc;

	return 0;
}

static void apollo_330p_510l_build_nvds_cfg(uint8_t *p, const bt_addr_t *addr)
{
	size_t o = 0;

	/*
	 * NVDS payload signature: ASCII "NVDS" (0x4e, 0x56, 0x44, 0x53).
	 * Marks the start of a controller NVDS configuration block for vendor HCI
	 * update (VS 0xFC80). Tags that follow carry boot/runtime parameters
	 * (LP drift, wakeup times, sleep enable) consumed by the CEVA controller
	 * firmware.
	 */
	p[o++] = 0x4e;
	p[o++] = 0x56;
	p[o++] = 0x44;
	p[o++] = 0x53;
	apollo_330p_510l_nvds_add_addr(p, &o, AMBIQ_NVDS_PARAM_ID_BD_ADDRESS, addr);
	apollo_330p_510l_nvds_add_u8(p, &o, AMBIQ_NVDS_PARAM_ID_MEM_WRITE_ENABLE, 1);
	apollo_330p_510l_nvds_add_le16(p, &o, AMBIQ_NVDS_PARAM_ID_LPCLK_DRIFT,
				       APOLLO_330P_510L_LPCLK_DRIFT_PPM);
	apollo_330p_510l_nvds_add_le16(p, &o, AMBIQ_NVDS_PARAM_ID_EXT_WAKEUP_TIME,
				       APOLLO_330P_510L_EXT_WAKEUP_TIME_US);
	apollo_330p_510l_nvds_add_le16(p, &o, AMBIQ_NVDS_PARAM_ID_OSC_WAKEUP_TIME,
				       APOLLO_330P_510L_OSC_WAKEUP_TIME_US);
	apollo_330p_510l_nvds_add_le16(p, &o, AMBIQ_NVDS_PARAM_ID_RM_WAKEUP_TIME,
				       APOLLO_330P_510L_RM_WAKEUP_TIME_US);
	/*
	 * HCI RAW / DTM UART bridges have no Ambiq host wake path. Keeping
	 * controller sleep/LP enabled leaves the RSS deaf to the first HCI
	 * commands from the tester (e.g. HCI_Reset). Force both off under RAW.
	 */
#if defined(CONFIG_BT_HCI_RAW)
	apollo_330p_510l_nvds_add_u8(p, &o, AMBIQ_NVDS_PARAM_ID_SLEEP_ENABLE, 0);
	apollo_330p_510l_nvds_add_u8(p, &o, AMBIQ_NVDS_PARAM_ID_LP_ENABLE, 0);
#else
	apollo_330p_510l_nvds_add_u8(p, &o, AMBIQ_NVDS_PARAM_ID_SLEEP_ENABLE, 1);
#if defined(CONFIG_BT_AMBIQ_RSS_LP)
	apollo_330p_510l_nvds_add_u8(p, &o, AMBIQ_NVDS_PARAM_ID_LP_ENABLE, 1);
#else
	apollo_330p_510l_nvds_add_u8(p, &o, AMBIQ_NVDS_PARAM_ID_LP_ENABLE, 0);
#endif
#endif /* CONFIG_BT_HCI_RAW */
	apollo_330p_510l_nvds_add_u8(p, &o, AMBIQ_NVDS_PARAM_ID_LE_QOS_ENABLE, 0);
	apollo_330p_510l_nvds_add_le32(p, &o, AMBIQ_NVDS_PARAM_ID_TRACER_CONFIG,
				       APOLLO_330P_510L_TRACER_CONFIG);
	__ASSERT_NO_MSG(o <= AMBIQ_NVDS_CFG_PAYLOAD_LEN);
	memset(&p[o], 0, AMBIQ_NVDS_CFG_PAYLOAD_LEN - o);
}

#if defined(CONFIG_BT_HCI_RAW)
#define APOLLO_IPC_VSC_CC_TIMEOUT_MS 1000U

static uint16_t g_ipc_vsc_pending_opcode;
static uint8_t g_ipc_vsc_cc_status;
static K_SEM_DEFINE(g_ipc_vsc_cc_done, 0, 1);

bool apollo_ipc_vsc_cc_consume(uint16_t opcode, uint8_t status)
{
	if ((opcode != 0U) && (opcode == g_ipc_vsc_pending_opcode)) {
		g_ipc_vsc_cc_status = status;
		g_ipc_vsc_pending_opcode = 0U;
		k_sem_give(&g_ipc_vsc_cc_done);
		return true;
	}

	return false;
}

static int hci_vs_cmd_send_sync(uint16_t opcode, const void *param, size_t param_len)
{
	struct net_buf *buf;
	struct bt_hci_cmd_hdr hdr;
	int err;

	hdr.opcode = sys_cpu_to_le16(opcode);
	hdr.param_len = (uint8_t)param_len;
	buf = bt_buf_get_tx(BT_BUF_CMD, K_NO_WAIT, &hdr, sizeof(hdr));
	if (!buf) {
		return -ENOBUFS;
	}
	if (param_len > 0U) {
		net_buf_add_mem(buf, param, param_len);
	}

	g_ipc_vsc_cc_status = 0xFFU;
	g_ipc_vsc_pending_opcode = opcode;
	k_sem_reset(&g_ipc_vsc_cc_done);

	err = bt_send(buf);
	if (err) {
		g_ipc_vsc_pending_opcode = 0U;
		net_buf_unref(buf);
		return err;
	}

	if (k_sem_take(&g_ipc_vsc_cc_done, K_MSEC(APOLLO_IPC_VSC_CC_TIMEOUT_MS)) != 0) {
		LOG_ERR("IPC VSC 0x%04x command-complete timeout", opcode);
		g_ipc_vsc_pending_opcode = 0U;
		return -ETIMEDOUT;
	}

	if (g_ipc_vsc_cc_status != 0U) {
		LOG_ERR("IPC VSC 0x%04x rejected, status=0x%02x", opcode, g_ipc_vsc_cc_status);
		return -EIO;
	}

	return 0;
}
#else  /* !CONFIG_BT_HCI_RAW */
bool apollo_ipc_vsc_cc_consume(uint16_t opcode, uint8_t status)
{
	ARG_UNUSED(opcode);
	ARG_UNUSED(status);
	return false;
}

static int hci_vs_cmd_send_sync(uint16_t opcode, const void *param, size_t param_len)
{
	struct net_buf *buf = NULL;
	struct net_buf *rsp = NULL;
	int err;

	if (param_len != 0U) {
		buf = bt_hci_cmd_alloc(K_FOREVER);
		if (!buf) {
			return -ENOBUFS;
		}
		net_buf_add_mem(buf, param, param_len);
	}

	err = bt_hci_cmd_send_sync(opcode, buf, &rsp);

	if (rsp != NULL) {
		net_buf_unref(rsp);
	}

	return err;
}
#endif /* CONFIG_BT_HCI_RAW */

static int apollo_330p_510l_vsc_update_nvds_param(const uint8_t nvds[AMBIQ_NVDS_CFG_PAYLOAD_LEN])
{
	return hci_vs_cmd_send_sync(AMBIQ_HCI_OP_VS_510L_UPDATE_NVDS, nvds,
				    AMBIQ_NVDS_CFG_PAYLOAD_LEN);
}

static void apollo_330p_510l_build_ll_features(uint8_t ll_features[8])
{
	ll_features[0] = (uint8_t)APOLLO_330P_510L_LL_FEATURES_BYTE0;
	ll_features[1] = (uint8_t)(APOLLO_330P_510L_LL_FEATURES_BYTE1 >> 8);
	ll_features[2] = (uint8_t)(APOLLO_330P_510L_LL_FEATURES_BYTE2 >> 16);
	ll_features[3] = (uint8_t)(APOLLO_330P_510L_LL_FEATURES_BYTE3 >> 24);
	ll_features[4] = (uint8_t)(APOLLO_330P_510L_LL_FEATURES_BYTE4 >> 32);
	ll_features[5] = (uint8_t)(APOLLO_330P_510L_LL_FEATURES_BYTE5 >> 40);
	ll_features[6] = (uint8_t)(APOLLO_330P_510L_LL_FEATURES_BYTE6 >> 48);
	ll_features[7] = (uint8_t)(APOLLO_330P_510L_LL_FEATURES_BYTE7 >> 56);
}

static int apollo_330p_510l_vsc_update_link_layer_feature(void)
{
	uint8_t ll_features[8];

	apollo_330p_510l_build_ll_features(ll_features);

	return hci_vs_cmd_send_sync(AMBIQ_HCI_OP_VS_510L_UPDATE_LL_FEATURE, ll_features,
				    sizeof(ll_features));
}

static int
apollo_330p_510l_vsc_update_tx_power_level(apollo_330p_510l_tx_power_level_t tx_power_level)
{
	const int8_t tx_pwr = tx_power_level;

	return hci_vs_cmd_send_sync(AMBIQ_HCI_OP_VS_510L_SET_TX_POWER, &tx_pwr, sizeof(tx_pwr));
}

int apollo_330p_510l_vsc_set_bd_address(const bt_addr_t *addr)
{
	return hci_vs_cmd_send_sync(AMBIQ_HCI_OP_VS_510L_SET_BD_ADDR, addr->val, sizeof(addr->val));
}

int apollo_330p_510l_vsc_get_conn_event_counter(uint16_t conn_handle)
{
	uint8_t param[sizeof(conn_handle)];

	sys_put_le16(conn_handle, param);

	return hci_vs_cmd_send_sync(AMBIQ_HCI_OP_VS_510L_GET_CON_EVT_CNT, param, sizeof(param));
}

int apollo_330p_510l_vsc_get_dtm_rssi(void)
{
	return hci_vs_cmd_send_sync(AMBIQ_HCI_OP_VS_510L_GET_DTM_RSSI, NULL, 0);
}

static int apollo_330p_510l_send_nvds_and_pre_reset_vs(const struct device *dev,
						       const struct bt_hci_setup_params *params)
{
	uint8_t nvds[AMBIQ_NVDS_CFG_PAYLOAD_LEN];
	bt_addr_t bd_addr;
	int err;

	ARG_UNUSED(dev);

	err = apollo_330p_510l_get_bd_address(params, &bd_addr);
	if (err != 0) {
		return err;
	}

	apollo_330p_510l_build_nvds_cfg(nvds, &bd_addr);

	err = apollo_330p_510l_vsc_update_nvds_param(nvds);
	if (err != 0) {
		return err;
	}
	k_sleep(K_MSEC(APOLLO_330P_510L_POST_NVDS_DELAY_MS));

	/*
	 * Send remaining vendor commands in controller-required order before HCI_Reset.
	 * Adjust payloads if the controller rejects these defaults.
	 */
	err = apollo_330p_510l_vsc_update_link_layer_feature();
	if (err != 0) {
		LOG_ERR("510L VS 0xFC82 failed: %d", err);
		return err;
	}

	err = apollo_330p_510l_vsc_update_tx_power_level(APOLLO_330P_510L_TX_POWER_LEVEL_DEFAULT);
	if (err != 0) {
		LOG_ERR("510L VS 0xFC83 failed: %d", err);
		return err;
	}

	err = apollo_330p_510l_vsc_set_bd_address(&bd_addr);
	if (err != 0) {
		LOG_ERR("510L VS 0xFC81 failed: %d", err);
		return err;
	}

	return 0;
}
#else  /* !(CONFIG_SOC_APOLLO510L || CONFIG_SOC_APOLLO330P) */
bool apollo_ipc_vsc_cc_consume(uint16_t opcode, uint8_t status)
{
	ARG_UNUSED(opcode);
	ARG_UNUSED(status);
	return false;
}
#endif /* CONFIG_SOC_APOLLO510L or CONFIG_SOC_APOLLO330P */

int bt_hci_transport_teardown(const struct device *dev)
{
	ARG_UNUSED(dev);

	int ret;

	/* Disable the radio subsystem */
	ret = am_rss_mgr_rss_enable(false);

	return ret;
}

int bt_hci_transport_setup(const struct device *dev)
{
	ARG_UNUSED(dev);

	int ret = 0;

	/* Enable the radio subsystem */
	ret = am_rss_mgr_rss_enable(true);
	if (ret != 0) {
		return ret;
	}

	ret = am_rss_mgr_ipc_shm_config();
	if (ret != 0) {
		return ret;
	}

	/* Push cached RFXTAL_CONFIG once IPC shared memory is ready. */
	ret = am_rss_mgr_rfxtal_push();

	return ret;
}

int bt_ipc_setup(const struct device *dev, const struct bt_hci_setup_params *params)
{
	ARG_UNUSED(params);

	int ret;
	struct net_buf *buf;

#if defined(CONFIG_SOC_APOLLO510L) || defined(CONFIG_SOC_APOLLO330P)
	buf = am_rss_mgr_rftrim_config();
	if (buf != NULL) {
		ret = bt_hci_send(dev, buf);
		if (ret != 0) {
			net_buf_unref(buf);
			return ret;
		}
	} else {
		LOG_WRN("RF trim IPC skipped (no Info1 trim)");
	}
#endif

	buf = am_rss_mgr_opmode_config(AM_RSS_OPMODE_NP);
	if (!buf) {
		return -ENOBUFS;
	}

	ret = bt_hci_send(dev, buf);
	if (ret != 0) {
		net_buf_unref(buf);
		return ret;
	}

#if defined(CONFIG_SOC_APOLLO510L) || defined(CONFIG_SOC_APOLLO330P)
	ret = apollo_330p_510l_send_nvds_and_pre_reset_vs(dev, params);
	if (ret != 0) {
		LOG_ERR("510L CEVA sleep/VS sequence failed: %d", ret);
		return ret;
	}
#endif

	return 0;
}
