/*
 * Copyright (c) 2025 Ambiq Micro Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file Ambiq radio subsystem manager functions. The radio subsystem is running
 * at another network processing core, which is only included in Apollo510L series
 * SoC now.
 */

#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/drivers/mbox.h>
#include <zephyr/logging/log.h>
#include <string.h>

#include <am_mcu_apollo.h>
#include <hal/am_hal_info.h>
#include <am_rss_mgr.h>

LOG_MODULE_REGISTER(rss_mgr, CONFIG_SOC_LOG_LEVEL);

BUILD_ASSERT(IS_ENABLED(CONFIG_DT_HAS_VND_MBOX_CONSUMER_ENABLED),
	     "Apollo510L radio subsystem management needs vendor mbox consumer support");

#define IPC_TX_POOL_BUF_SIZE (256)
#define IPC_TX_POOL_BUF_NUM  (1)

/*
 * For TrimVer >= 2.4, RF trim data is stored in two separate INFO1 sections
 * with a reserved gap between them.
 */
#define AM_RSS_RF_TRIM_SECTION0_SIZE     0x90
#define AM_RSS_RF_TRIM_RESERVED_GAP_SIZE 0xb0
#define AM_RSS_RF_TRIM_SECTION1_SIZE     0x50
#define AM_RSS_RF_TRIM_SECTION1_OFFSET                                                             \
	(AM_RSS_RF_TRIM_SECTION0_SIZE + AM_RSS_RF_TRIM_RESERVED_GAP_SIZE)
#define AM_RSS_RF_TRIM_SIZE (AM_RSS_RF_TRIM_SECTION0_SIZE + AM_RSS_RF_TRIM_SECTION1_SIZE)

NET_BUF_POOL_FIXED_DEFINE(ipc_tx_pool, IPC_TX_POOL_BUF_NUM, IPC_TX_POOL_BUF_SIZE, 0, NULL);

static const struct mbox_dt_spec vnd_mbox_tx = MBOX_DT_SPEC_GET(DT_PATH(mbox_consumer), tx);
static const struct mbox_dt_spec vnd_mbox_rx = MBOX_DT_SPEC_GET(DT_PATH(mbox_consumer), rx);
static K_SEM_DEFINE(sem_ipc_cfg, 0, 1);
static bool ipc_shm_configured;
static bool vnd_mbox_cb_registered;
static bool rfxtal_configured;
static bool rfxtal_pushed;
static uint32_t rfxtal_cfg_status;

/* Set by mbox write; cleared when RFXTAL_*_RSP is read. True blocks Buck LP. */
extern bool g_bMoxMsgPending;

static void mbox_callback(const struct device *dev, mbox_channel_id_t channel_id, void *user_data,
			  struct mbox_msg *msg)
{
	uint32_t rxdata = 0;

	if (msg->size != sizeof(uint32_t)) {
		LOG_ERR("Received mbox message size is not expected");
		return;
	}

	if (channel_id != vnd_mbox_rx.channel_id) {
		LOG_ERR("Received channel id is incorrect");
		return;
	}

	memcpy(&rxdata, msg->data, msg->size);
	am_hal_ipc_mbox_service(rxdata);
}

static void ipc_shm_config_rsp_handler(void *pArg)
{
	k_sem_give(&sem_ipc_cfg);
}

/*
 * Register the vendor mbox callback before RSS boot so RFXTAL_*_RSP words on
 * the IPC IRQ are forwarded to am_hal_ipc_mbox_service. Enable the channel
 * after bootup.
 */
static int vnd_mbox_register(void)
{
	int ret;

	if (vnd_mbox_cb_registered) {
		return 0;
	}

	am_hal_ipc_mbox_handler_register(AM_HAL_IPC_MBOX_SIGNAL_MSG_IPC_SHM_CONFIG_RSP,
					 ipc_shm_config_rsp_handler, NULL);

	ret = mbox_register_callback_dt(&vnd_mbox_rx, mbox_callback, NULL);
	if (ret < 0) {
		LOG_ERR("Could not register callback (%d)", ret);
		return ret;
	}

	vnd_mbox_cb_registered = true;
	return 0;
}

static int vnd_mbox_enable(void)
{
	int ret;

	ret = mbox_set_enabled_dt(&vnd_mbox_rx, true);
	if ((ret < 0) && (ret != -EALREADY)) {
		LOG_ERR("Could not enable RX channel %d (%d)", vnd_mbox_rx.channel_id, ret);
		return ret;
	}

	return 0;
}

int am_rss_mgr_ipc_shm_config(void)
{
	int ret = 0;
	struct mbox_msg rsp_msg = {0};
	uint32_t config[] = {AM_HAL_IPC_MBOX_SIGNAL_MSG_IPC_SHM_CONFIG_REQ, 3,
			     DT_REG_ADDR(DT_NODELABEL(sram_ipc)),
			     DT_REG_SIZE(DT_NODELABEL(sram_ipc)),
			     DT_PROP(DT_NODELABEL(ipc0), zephyr_buffer_size)};
	/* Skip if the IPC share memory has been already configured */
	if (ipc_shm_configured) {
		return 0;
	}

	rsp_msg.size = sizeof(uint32_t);
	for (uint8_t i = 0; i < sizeof(config) / sizeof(uint32_t); i++) {
		rsp_msg.data = (void *)&config[i];
		mbox_send_dt(&vnd_mbox_tx, &rsp_msg);
	}

	ret = k_sem_take(&sem_ipc_cfg, K_SECONDS(2));
	if (ret) {
		LOG_ERR("IPC share memory configuration fail with %d", ret);
		return ret;
	}

	ipc_shm_configured = true;

	return 0;
}

struct net_buf *am_rss_mgr_opmode_config(am_rss_opmode_e opmode)
{
	struct net_buf *buf;
	struct am_ipc_sys_set_rss_opmode_req_t req;
	req.hdr.type = AM_IPC_PACKET_TYPE_SYS_REQ;
	req.hdr.opcode = AM_IPC_SYS_OP_SET_RSS_OPMODE;
	req.hdr.size = 1;
	req.mode = opmode;

	buf = net_buf_alloc(&ipc_tx_pool, K_FOREVER);
	if (!buf) {
		LOG_ERR("Unable to allocate a IPC TX buffer");
		return NULL;
	}

	net_buf_add_mem(buf, &req, sizeof(req));
	k_busy_wait(200);

	return buf;
}

struct am_ipc_sys_set_rftrim_req {
	struct am_ipc_packet_sys_common_hdr hdr;
	uint8_t data[AM_RSS_RF_TRIM_SIZE];
} __packed;

#if defined(CONFIG_BT_AMBIQ_RFXTAL_CUSTOM_CONFIG)
/* Offsets within the RF trim blob for XOCONFIG / OSCTRIM / RADIOTUNE */
#define AM_RSS_RF_TRIM_XTAL_CONFIG_OFFSET 0x04
#define AM_RSS_RF_TRIM_XTAL_TRIM_OFFSET   0x08
#define AM_RSS_RF_TRIM_RF_TUNE_OFFSET     0x0c

static void rss_rftrim_apply_custom_rfxtal(uint8_t *rf_trim)
{
	uint32_t xo_config = CONFIG_BT_AMBIQ_RFXTAL_XO_CONFIG;
	uint32_t radio_tune = CONFIG_BT_AMBIQ_RFXTAL_RADIO_TUNE;

	/*
	 * Overlay board RFXTAL fields onto the Info1 blob so SET_RFTRIM keeps
	 * the same XO / radio-tune values already programmed via RFXTAL_CONFIG.
	 */
	rf_trim[AM_RSS_RF_TRIM_XTAL_TRIM_OFFSET] = (uint8_t)CONFIG_BT_AMBIQ_RFXTAL_XO_FREQ_TRIM;
	memcpy(&rf_trim[AM_RSS_RF_TRIM_XTAL_CONFIG_OFFSET], &xo_config, sizeof(xo_config));
	memcpy(&rf_trim[AM_RSS_RF_TRIM_RF_TUNE_OFFSET], &radio_tune, sizeof(radio_tune));
}
#endif

static int rss_rftrim_info_read(uint8_t *rf_trim)
{
	am_hal_status_e st;
	uint32_t trim_main_ver = 0;
	uint32_t trim_sub_ver = 0;
	bool otp_powered = false;
	int ret = -ENOENT;

	if (PWRCTRL->DEVPWRSTATUS_b.PWRSTOTP == 0) {
		am_hal_pwrctrl_periph_enable(AM_HAL_PWRCTRL_PERIPH_OTP);
		otp_powered = true;
	}

	st = am_hal_info1_read(AM_HAL_INFO_INFOSPACE_CURRENT_INFO1, AM_REG_OTP_INFO1_TRIM_REV_O / 4,
			       1, &trim_main_ver);
	st |= am_hal_info1_read(AM_HAL_INFO_INFOSPACE_CURRENT_INFO1,
				AM_REG_OTP_INFO1_PGM_INFO_O / 4, 1, &trim_sub_ver);
	if (st != AM_HAL_STATUS_SUCCESS) {
		ret = -EIO;
	} else if ((trim_main_ver > 2) || ((trim_main_ver == 2) && ((trim_sub_ver & 0x0f) >= 4))) {
		/* RF trim is available for Info1 TrimVer >= 2.4 */
		st = am_hal_info1_read(AM_HAL_INFO_INFOSPACE_CURRENT_INFO1,
				       AM_REG_OTP_INFO1_RFTRIM_TRIM_VER_O / 4,
				       AM_RSS_RF_TRIM_SECTION0_SIZE / 4, (uint32_t *)rf_trim);
		if (st != AM_HAL_STATUS_SUCCESS) {
			ret = -EIO;
		} else if (rf_trim[0] != 0) {
			st = am_hal_info1_read(AM_HAL_INFO_INFOSPACE_CURRENT_INFO1,
					       (AM_REG_OTP_INFO1_RFTRIM_TRIM_VER_O +
						AM_RSS_RF_TRIM_SECTION1_OFFSET) /
						       4,
					       AM_RSS_RF_TRIM_SECTION1_SIZE / 4,
					       (uint32_t *)&rf_trim[AM_RSS_RF_TRIM_SECTION0_SIZE]);
			if (st != AM_HAL_STATUS_SUCCESS) {
				ret = -EIO;
			} else {
#if defined(CONFIG_BT_AMBIQ_RFXTAL_CUSTOM_CONFIG)
				rss_rftrim_apply_custom_rfxtal(rf_trim);
#endif
				ret = 0;
			}
		}
	}

	if (otp_powered) {
		am_hal_pwrctrl_periph_disable(AM_HAL_PWRCTRL_PERIPH_OTP);
	}

	return ret;
}

static void rss_rfxtal_configure(void)
{
	uint32_t status;

	/*
	 * Cache RFXTAL once before RSS power-up. Auto-send is disabled so
	 * rss_bootup does not emit RFXTAL_CONFIG_REQ; am_rss_mgr_rfxtal_push()
	 * sends after IPC shared memory is ready.
	 */
	if (rfxtal_configured) {
		return;
	}

	am_hal_clkmgr_rfxtal_auto_send_set(false);

#if defined(CONFIG_BT_AMBIQ_RFXTAL_CUSTOM_CONFIG)
	static const am_hal_clkmgr_rfxtal_config_t rfxtal_cfg = {
		.ui32XOFreqTrim = CONFIG_BT_AMBIQ_RFXTAL_XO_FREQ_TRIM,
		.ui32XOConfig = CONFIG_BT_AMBIQ_RFXTAL_XO_CONFIG,
		.ui32RadioTune = CONFIG_BT_AMBIQ_RFXTAL_RADIO_TUNE,
	};

	/* Custom config is cached even when Info1 has no RF trim. */
	status = am_hal_clkmgr_control(AM_HAL_CLKMGR_CONFIGURE_RFXTAL, (void *)&rfxtal_cfg);
#else
	status = am_hal_clkmgr_control(AM_HAL_CLKMGR_CONFIGURE_RFXTAL, NULL);
#endif

	rfxtal_cfg_status = status;
	rfxtal_configured = true;
}

static void rss_rfxtal_report(void)
{
#if defined(CONFIG_BT_AMBIQ_RFXTAL_CUSTOM_CONFIG)
	if (rfxtal_cfg_status != AM_HAL_STATUS_SUCCESS) {
		/*
		 * HAL may still report a prior Info1 read status after caching
		 * the custom config; do not fail RSS bring-up.
		 */
		LOG_WRN("RFXTAL custom config status 0x%08x", rfxtal_cfg_status);
	} else {
		LOG_INF("RFXTAL custom config cached");
	}
#else
	if (rfxtal_cfg_status != AM_HAL_STATUS_SUCCESS) {
		LOG_WRN("RFXTAL Info1 trim unavailable (0x%08x); using RSS defaults",
			rfxtal_cfg_status);
	} else {
		LOG_INF("RFXTAL Info1 trim cached");
	}
#endif
}

static void rss_ipc_pending_clear(void)
{
	if (g_bMoxMsgPending) {
		g_bMoxMsgPending = false;
		am_hal_sysctrl_ipc_pending_notify(false);
		LOG_WRN("Cleared sticky IPC pending");
	}
}

static void rss_mbox_drain(void)
{
	while (AM_HAL_IPC_MBOX_STATUS_IN_PEND) {
		am_hal_ipc_mbox_msg_handler();
	}
}

int am_rss_mgr_rfxtal_push(void)
{
	uint32_t status;
	unsigned int key;

	if (rfxtal_pushed) {
		return 0;
	}

	if (!rfxtal_configured) {
		rss_rfxtal_configure();
	}
	rss_rfxtal_report();

	/* Hold IRQs while pushing so the HAL poll owns the RFXTAL_CONFIG RSP. */
	key = irq_lock();
	status = am_hal_clkmgr_rfxtal_config_push();
	rss_mbox_drain();
	rss_ipc_pending_clear();
	irq_unlock(key);

	am_hal_clkmgr_rfxtal_auto_send_set(true);

	if (status == AM_HAL_STATUS_TIMEOUT) {
		LOG_WRN("RFXTAL_CONFIG push timed out (0x%08x)", status);
		/* Non-fatal: SET_RFTRIM may still apply custom trim. */
		return 0;
	}

	if (status != AM_HAL_STATUS_SUCCESS) {
		LOG_WRN("RFXTAL_CONFIG push status 0x%08x", status);
		return 0;
	}

	rfxtal_pushed = true;
	LOG_INF("RFXTAL_CONFIG pushed to RSS");
	return 0;
}

struct net_buf *am_rss_mgr_rftrim_config(void)
{
	struct net_buf *buf;
	struct am_ipc_sys_set_rftrim_req req;
	int ret;

	memset(&req, 0, sizeof(req));

	ret = rss_rftrim_info_read(req.data);
	if (ret) {
		LOG_WRN("RF trim Info1 read failed (%d)", ret);
		if (IS_ENABLED(CONFIG_BT_AMBIQ_RFXTAL_CUSTOM_CONFIG)) {
			LOG_WRN("SET_RFTRIM overlay skipped; HAL RFXTAL_CONFIG still applies if "
				"cached");
		}
		return NULL;
	}

	req.data[1] = (uint8_t)MCUCTRL->CHIPREV;
	req.hdr.type = AM_IPC_PACKET_TYPE_SYS_REQ;
	req.hdr.opcode = AM_IPC_SYS_OP_SET_RFTRIM;
	req.hdr.size = AM_RSS_RF_TRIM_SIZE;

	buf = net_buf_alloc(&ipc_tx_pool, K_FOREVER);
	if (!buf) {
		LOG_ERR("Unable to allocate IPC TX buffer for RF trim");
		return NULL;
	}

	net_buf_add_mem(buf, &req, sizeof(req));
	k_busy_wait(200);

	return buf;
}

int am_rss_mgr_rss_enable(bool on)
{
	int ret = 0;

	if (on) {
		ret = vnd_mbox_register();
		if (ret < 0) {
			return ret;
		}

		rss_rfxtal_configure();

		ret = am_hal_pwrctrl_rss_bootup();
		if ((ret != AM_HAL_STATUS_SUCCESS) && (ret != AM_HAL_STATUS_IN_USE)) {
			LOG_ERR("RSS bootup failed %d", ret);
			rss_ipc_pending_clear();
			return -EIO;
		}

		ret = vnd_mbox_enable();
	} else {
		uint32_t user_count = 0;

		/* Check if crystal in radio subsystem is used by other peripherals */
		ret = am_hal_clkmgr_clock_status_get(AM_HAL_CLKMGR_CLK_ID_XTAL_HS, &user_count);
		if (ret != AM_HAL_STATUS_SUCCESS) {
			LOG_ERR("Clock status getting failed %d", ret);
			return -EIO;
		}

		if (user_count == 0) {
			ret = am_hal_pwrctrl_rss_pwroff();
			if (ret != AM_HAL_STATUS_SUCCESS) {
				LOG_ERR("RSS pwroff failed %d", ret);
				return -EIO;
			}
			ret = mbox_set_enabled_dt(&vnd_mbox_rx, false);

			ipc_shm_configured = false;
			rfxtal_pushed = false;
			/* Keep cached RFXTAL; send again on the next rfxtal_push(). */
			am_hal_clkmgr_rfxtal_auto_send_set(false);
		}
	}

	return ret;
}
