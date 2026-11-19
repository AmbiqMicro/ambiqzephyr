/*
 * Copyright (c) 2026 Ambiq Micro Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT ambiq_spid_fd

#include <zephyr/cache.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/pm/policy.h>

#include <soc.h>

LOG_MODULE_REGISTER(spi_ambiq_spid_fd, CONFIG_SPI_LOG_LEVEL);

#include "spi_context.h"

#define SPID_FD_BUFFER_SIZE     CONFIG_SPI_AMBIQ_SPID_FD_BUFFER_SIZE
#define SPID_FD_DMA_BUFFER_SIZE ROUND_UP(SPID_FD_BUFFER_SIZE, 32)
#define SPID_FD_CHANNELS(cfg)   ((cfg)->paired ? 2 : 1)
#define SPID_FD_DONE_RX         BIT(AM_HAL_IOS_READ)
#define SPID_FD_DONE_TX         BIT(AM_HAL_IOS_WRITE)
#define SPID_FD_INT_ERROR                                                                          \
	(AM_HAL_IOS_INT_DERR | AM_HAL_IOS_INT_FOVFL | AM_HAL_IOS_INT_FUNDFL | AM_HAL_IOS_INT_FRDERR)

struct spi_ambiq_spid_fd_config {
	const struct pinctrl_dev_config *pcfg;
	void (*irq_config)(void);
	uint8_t module;
	bool paired;
	uint8_t *tx_buffer;
	uint8_t *rx_buffer;
};

struct spi_ambiq_spid_fd_data {
	struct spi_context ctx;
	struct k_spinlock lock;
	struct k_work completion_work;
	const struct device *dev;
	void *handle[2];
	uint32_t rx_count;
	size_t tx_len;
	size_t rx_len;
	uint8_t done;
	uint8_t expected;
	int status;
	bool active;
	bool short_frame;
	bool completing;
};

static void spi_ambiq_spid_fd_read_complete(uint32_t status, void *context)
{
	struct spi_ambiq_spid_fd_data *data = context;

	data->done |= SPID_FD_DONE_RX;
	if (status != AM_HAL_STATUS_SUCCESS) {
		LOG_ERR("RX failed: %u", status);
		data->status = -EIO;
	}
}

static void spi_ambiq_spid_fd_stop(const struct device *dev)
{
	const struct spi_ambiq_spid_fd_config *cfg = dev->config;
	struct spi_ambiq_spid_fd_data *data = dev->data;

	for (int i = 0; i < SPID_FD_CHANNELS(cfg); i++) {
		am_hal_ios_interrupt_disable(data->handle[i], AM_HAL_IOS_INT_ALL);
		am_hal_ios_dma_transfer_abort(data->handle[i]);
		am_hal_ios_disable(data->handle[i]);
		am_hal_ios_interrupt_clear(data->handle[i], AM_HAL_IOS_INT_ALL);
	}
}

static int spi_ambiq_spid_fd_complete(const struct device *dev)
{
	struct spi_ambiq_spid_fd_data *data = dev->data;
	const struct spi_ambiq_spid_fd_config *cfg = dev->config;
	struct spi_context *ctx = &data->ctx;
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	int status = data->status;
	size_t offset = 0;

	if (!status && data->short_frame && !(data->done & SPID_FD_DONE_RX)) {
		uint8_t module = cfg->module + (cfg->paired ? 1 : 0);
		uint32_t count = IOSLAVEn(module)->DMATOTCOUNT;
		size_t received = FIELD_GET(IOSLAVEFD0_DMATOTCOUNT_XFRCOUNT_Msk, count);
		size_t stored = MAX(data->tx_len, data->rx_len) -
				FIELD_GET(IOSLAVEFD0_DMATOTCOUNT_TOTCOUNT_Msk, count);

		data->rx_count = MIN(received, data->rx_len);
		if (stored < data->rx_count) {
			/* Bytes remaining in the DMA FIFO have not reached the receive buffer. */
			status = -EIO;
		}
	}
	spi_ambiq_spid_fd_stop(dev);
	k_spin_unlock(&data->lock, key);

	if (!status) {
		size_t received = MIN(data->rx_len, data->rx_count);

		sys_cache_data_invd_range(cfg->rx_buffer, SPID_FD_BUFFER_SIZE);
		while (offset < received) {
			size_t len = MIN(ctx->rx_len, received - offset);

			if (ctx->rx_buf != NULL) {
				memcpy(ctx->rx_buf, cfg->rx_buffer + offset, len);
			}
			offset += len;
			spi_context_update_rx(ctx, 1, len);
		}
		ctx->recv_frames = received;
	}

	key = k_spin_lock(&data->lock);
	data->active = false;
	k_spin_unlock(&data->lock, key);
	pm_policy_state_lock_put(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);
	pm_policy_state_lock_put(PM_STATE_SUSPEND_TO_IDLE, PM_ALL_SUBSTATES);
	(void)pm_device_runtime_put(dev);
	return status;
}

static void spi_ambiq_spid_fd_completion_work(struct k_work *work)
{
	struct spi_ambiq_spid_fd_data *data =
		CONTAINER_OF(work, struct spi_ambiq_spid_fd_data, completion_work);
	int status = spi_ambiq_spid_fd_complete(data->dev);

	spi_context_complete(&data->ctx, data->dev, status);
}

static void spi_ambiq_spid_fd_isr(const struct device *dev)
{
	const struct spi_ambiq_spid_fd_config *cfg = dev->config;
	struct spi_ambiq_spid_fd_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);

	if (!data->active || data->completing) {
		k_spin_unlock(&data->lock, key);
		return;
	}
	for (int i = 0; i < SPID_FD_CHANNELS(cfg); i++) {
		uint32_t status;
		uint8_t module = cfg->module + i;
		uint32_t count = IOSLAVEn(module)->DMATOTCOUNT;
		size_t transferred = FIELD_GET(IOSLAVEFD0_DMATOTCOUNT_XFRCOUNT_Msk, count);

		am_hal_ios_interrupt_status_get(data->handle[i], true, &status);
		am_hal_ios_interrupt_clear(data->handle[i], status);
		am_hal_ios_interrupt_service(data->handle[i], status);
		if ((status & AM_HAL_IOS_INT_XCMPRF) &&
		    (cfg->paired ? i == 0 : data->expected == SPID_FD_DONE_TX)) {
			/* DMAFSIZE is not valid for memory-to-peripheral transfers. */
			data->done |= SPID_FD_DONE_TX;
			if (cfg->paired && transferred > 0 &&
			    transferred - 1 < MAX(data->tx_len, data->rx_len)) {
				data->short_frame = true;
			}
		}
		if (!cfg->paired && (status & AM_HAL_IOS_INT_XCMPWF) &&
		    data->expected == SPID_FD_DONE_RX && transferred < data->rx_len) {
			data->short_frame = true;
		}
		if (status & SPID_FD_INT_ERROR) {
			data->status = -EIO;
		}
	}

	if (data->status || data->short_frame || data->done == data->expected) {
		data->completing = true;
		for (int i = 0; i < SPID_FD_CHANNELS(cfg); i++) {
			am_hal_ios_interrupt_disable(data->handle[i], AM_HAL_IOS_INT_ALL);
		}
#ifdef CONFIG_SPI_ASYNC
		if (data->ctx.asynchronous) {
			k_work_submit(&data->completion_work);
		} else {
#endif
			/* Let the synchronous caller finish the transfer in its own thread. */
			spi_context_complete(&data->ctx, dev, 0);
#ifdef CONFIG_SPI_ASYNC
		}
#endif
	}
	k_spin_unlock(&data->lock, key);
}

static int spi_ambiq_spid_fd_configure(const struct device *dev, const struct spi_config *config)
{
	const struct spi_ambiq_spid_fd_config *cfg = dev->config;
	struct spi_ambiq_spid_fd_data *data = dev->data;
	am_hal_ios_config_t ios_config = {
		.ui32InterfaceSelect = AM_HAL_IOS_USE_SPI,
		.ui32ROBase = 0,
		.ui32FIFOBase = 8,
		.ui32RAMBase = AM_HAL_IOSFD_FIFO_MAX_SIZE,
		.ui32FIFOThreshold = AM_HAL_IOSFD_FIFO_MAX_SIZE / 2,
		.ui8WrapEnabled = 1,
	};
	static const uint32_t modes[] = {
		AM_HAL_IOS_SPIMODE_0,
		AM_HAL_IOS_SPIMODE_1,
		AM_HAL_IOS_SPIMODE_2,
		AM_HAL_IOS_SPIMODE_3,
	};
	unsigned int mode = ((config->operation & SPI_MODE_CPOL) ? 2 : 0) |
			    ((config->operation & SPI_MODE_CPHA) ? 1 : 0);

	if (!(config->operation & SPI_OP_MODE_PERIPHERAL) ||
	    SPI_WORD_SIZE_GET(config->operation) != 8 ||
	    (config->operation &
	     (SPI_HALF_DUPLEX | SPI_MODE_LOOP | SPI_CS_ACTIVE_HIGH | SPI_HOLD_ON_CS)) ||
	    (config->operation & SPI_LINES_MASK) != SPI_LINES_SINGLE) {
		return -ENOTSUP;
	}
	if (config->peripheral || spi_cs_is_gpio(config)) {
		return -EINVAL;
	}

	ios_config.ui32InterfaceSelect |= modes[mode];
	if (config->operation & SPI_TRANSFER_LSB) {
		ios_config.ui32InterfaceSelect |= AM_HAL_IOS_LSB_FIRST;
	}
	for (int i = 0; i < SPID_FD_CHANNELS(cfg); i++) {
		am_hal_ios_disable(data->handle[i]);
		if (am_hal_ios_configure(data->handle[i], &ios_config) != AM_HAL_STATUS_SUCCESS) {
			return -EIO;
		}
		am_hal_ios_interrupt_clear(data->handle[i], AM_HAL_IOS_INT_ALL);
	}
	data->ctx.config = config;
	return 0;
}

static int spi_ambiq_spid_fd_buffer_length(const struct spi_buf_set *buffers)
{
	size_t len = 0;

	if (buffers == NULL) {
		return 0;
	}
	for (size_t i = 0; i < buffers->count; i++) {
		if (buffers->buffers[i].len > SPID_FD_BUFFER_SIZE - len) {
			return -EMSGSIZE;
		}
		len += buffers->buffers[i].len;
	}
	return len;
}

static int spi_ambiq_spid_fd_transceive_impl(const struct device *dev,
					     const struct spi_config *config,
					     const struct spi_buf_set *tx,
					     const struct spi_buf_set *rx, bool asynchronous,
					     spi_callback_t callback, void *userdata)
{
	const struct spi_ambiq_spid_fd_config *cfg = dev->config;
	struct spi_ambiq_spid_fd_data *data = dev->data;
	struct spi_context *ctx = &data->ctx;
	am_hal_ios_transfer_t transfer = {0};
	int tx_len = spi_ambiq_spid_fd_buffer_length(tx);
	int rx_len = spi_ambiq_spid_fd_buffer_length(rx);
	int ret;
	size_t offset = 0;
	k_spinlock_key_t key;

	if (tx_len < 0 || rx_len < 0) {
		return -EMSGSIZE;
	}
	if (!cfg->paired && tx_len && rx_len) {
		return -ENOTSUP;
	}
	spi_context_lock(ctx, asynchronous, callback, userdata, config);
	ret = pm_device_runtime_get(dev);
	if (ret < 0) {
		goto release;
	}
	ret = spi_ambiq_spid_fd_configure(dev, config);
	if (ret) {
		goto power_put;
	}
	spi_context_buffers_setup(ctx, tx, rx, 1);
	if (!tx_len && !rx_len) {
		spi_context_complete(ctx, dev, 0);
		ret = spi_context_wait_for_completion(ctx);
		goto power_put;
	}
	data->tx_len = tx_len;
	data->rx_len = rx_len;
	memset(cfg->tx_buffer, 0, SPID_FD_BUFFER_SIZE);
	while (spi_context_tx_on(ctx)) {
		size_t len = ctx->tx_len;

		if (ctx->tx_buf != NULL) {
			memcpy(cfg->tx_buffer + offset, ctx->tx_buf, len);
		}
		offset += len;
		spi_context_update_tx(ctx, 1, len);
	}
	sys_cache_data_flush_range(cfg->tx_buffer, SPID_FD_BUFFER_SIZE);
	sys_cache_data_flush_and_invd_range(cfg->rx_buffer, SPID_FD_BUFFER_SIZE);
	transfer.pui32TxBuffer = (uint32_t *)cfg->tx_buffer;
	transfer.pui32RxBuffer = (uint32_t *)cfg->rx_buffer;
	transfer.pui32BytesTransferred[AM_HAL_IOS_READ] = &data->rx_count;
	transfer.pfnCallback[AM_HAL_IOS_READ] = spi_ambiq_spid_fd_read_complete;
	transfer.pvContext[AM_HAL_IOS_READ] = data;
	pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_IDLE, PM_ALL_SUBSTATES);
	pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);
	key = k_spin_lock(&data->lock);
	data->active = true;
	data->status = 0;
	data->done = 0;
	data->short_frame = false;
	data->completing = false;
	data->rx_count = 0;
	if (cfg->paired) {
		data->expected = SPID_FD_DONE_RX | SPID_FD_DONE_TX;
		transfer.eDirection = AM_HAL_IOS_FD;
		transfer.ui32NumBytes[AM_HAL_IOS_READ] = MAX(tx_len, rx_len);
		transfer.ui32NumBytes[AM_HAL_IOS_WRITE] = MAX(tx_len, rx_len);
		am_hal_ios_interrupt_enable(data->handle[0],
					    AM_HAL_IOS_INT_XCMPRF | SPID_FD_INT_ERROR);
		am_hal_ios_interrupt_enable(data->handle[1],
					    AM_HAL_IOS_INT_DCMP | SPID_FD_INT_ERROR);
		ret = am_hal_ios_dma_fullduplex_transfer(data->handle[0], data->handle[1],
							 &transfer);
	} else {
		transfer.eDirection = tx_len ? AM_HAL_IOS_WRITE : AM_HAL_IOS_READ;
		data->expected = BIT(transfer.eDirection);
		transfer.ui32NumBytes[transfer.eDirection] = MAX(tx_len, rx_len);
		am_hal_ios_interrupt_enable(
			data->handle[0],
			AM_HAL_IOS_INT_DCMP | SPID_FD_INT_ERROR |
				(tx_len ? AM_HAL_IOS_INT_XCMPRF : AM_HAL_IOS_INT_XCMPWF));
		ret = am_hal_ios_dma_transfer(data->handle[0], &transfer);
	}
	if (ret != AM_HAL_STATUS_SUCCESS) {
		spi_ambiq_spid_fd_stop(dev);
		data->active = false;
	}
	k_spin_unlock(&data->lock, key);
	if (ret != AM_HAL_STATUS_SUCCESS) {
		pm_policy_state_lock_put(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);
		pm_policy_state_lock_put(PM_STATE_SUSPEND_TO_IDLE, PM_ALL_SUBSTATES);
		ret = -EIO;
		goto power_put;
	}
	ret = spi_context_wait_for_completion(ctx);
	if (!asynchronous) {
		ret = spi_ambiq_spid_fd_complete(dev);
		if (!ret) {
			ret = ctx->recv_frames;
		}
	}
	goto release;

power_put:
	(void)pm_device_runtime_put(dev);
release:
	spi_context_release(ctx, ret);
	return ret;
}

static int spi_ambiq_spid_fd_transceive(const struct device *dev, const struct spi_config *config,
					const struct spi_buf_set *tx, const struct spi_buf_set *rx)
{
	return spi_ambiq_spid_fd_transceive_impl(dev, config, tx, rx, false, NULL, NULL);
}

#ifdef CONFIG_SPI_ASYNC
static int spi_ambiq_spid_fd_transceive_async(const struct device *dev,
					      const struct spi_config *config,
					      const struct spi_buf_set *tx,
					      const struct spi_buf_set *rx, spi_callback_t callback,
					      void *userdata)
{
	return spi_ambiq_spid_fd_transceive_impl(dev, config, tx, rx, true, callback, userdata);
}
#endif

static int spi_ambiq_spid_fd_release(const struct device *dev, const struct spi_config *config)
{
	struct spi_ambiq_spid_fd_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	int ret = data->active ? -EBUSY : 0;

	if (!ret && !spi_context_configured(&data->ctx, config)) {
		ret = -EINVAL;
	}
	k_spin_unlock(&data->lock, key);
	if (!ret) {
		spi_context_unlock_unconditionally(&data->ctx);
	}
	return ret;
}

#ifdef CONFIG_PM_DEVICE
static int spi_ambiq_spid_fd_pm_action(const struct device *dev, enum pm_device_action action)
{
	const struct spi_ambiq_spid_fd_config *cfg = dev->config;
	struct spi_ambiq_spid_fd_data *data = dev->data;
	am_hal_sysctrl_power_state_e state;
	int ret;

	if (data->active) {
		return -EBUSY;
	}
	switch (action) {
	case PM_DEVICE_ACTION_RESUME:
		ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
		state = AM_HAL_SYSCTRL_WAKE;
		break;
	case PM_DEVICE_ACTION_SUSPEND:
		ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_SLEEP);
		if (ret == -ENOENT) {
			ret = 0;
		}
		state = AM_HAL_SYSCTRL_DEEPSLEEP;
		break;
	default:
		return -ENOTSUP;
	}
	if (ret < 0) {
		return ret;
	}
	for (int i = 0; i < SPID_FD_CHANNELS(cfg); i++) {
		if (am_hal_ios_power_ctrl(data->handle[i], state, true) != AM_HAL_STATUS_SUCCESS) {
			return -EIO;
		}
	}
	return 0;
}
#endif

static int spi_ambiq_spid_fd_init(const struct device *dev)
{
	const struct spi_ambiq_spid_fd_config *cfg = dev->config;
	struct spi_ambiq_spid_fd_data *data = dev->data;
	int initialized = 0;
	int ret;

	data->dev = dev;
	k_work_init(&data->completion_work, spi_ambiq_spid_fd_completion_work);
	for (int i = 0; i < SPID_FD_CHANNELS(cfg); i++) {
		if (am_hal_ios_initialize(cfg->module + i, &data->handle[i]) !=
		    AM_HAL_STATUS_SUCCESS) {
			ret = -ENODEV;
			goto cleanup;
		}
		initialized++;
		if (am_hal_ios_power_ctrl(data->handle[i], AM_HAL_SYSCTRL_WAKE, false) !=
		    AM_HAL_STATUS_SUCCESS) {
			ret = -EIO;
			goto cleanup;
		}
		am_hal_ios_interrupt_disable(data->handle[i], AM_HAL_IOS_INT_ALL);
		am_hal_ios_interrupt_clear(data->handle[i], AM_HAL_IOS_INT_ALL);
	}
	ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		goto cleanup;
	}
	cfg->irq_config();
	spi_context_unlock_unconditionally(&data->ctx);
	return 0;

cleanup:
	for (int i = initialized - 1; i >= 0; i--) {
		am_hal_ios_power_ctrl(data->handle[i], AM_HAL_SYSCTRL_DEEPSLEEP, false);
		am_hal_ios_uninitialize(data->handle[i]);
	}
	return ret;
}

static DEVICE_API(spi, spi_ambiq_spid_fd_api) = {
	.transceive = spi_ambiq_spid_fd_transceive,
#ifdef CONFIG_SPI_ASYNC
	.transceive_async = spi_ambiq_spid_fd_transceive_async,
#endif
	.release = spi_ambiq_spid_fd_release,
};

#define SPID_FD_PAIR_ASSERT(n)                                                                     \
	BUILD_ASSERT(DT_INST_REG_ADDR(n) == IOSLAVEFD0_BASE, "Pair must start at channel 0");      \
	BUILD_ASSERT(DT_REG_ADDR(DT_INST_PHANDLE(n, rx_channel)) == IOSLAVEFD1_BASE,               \
		     "RX channel must be channel 1");                                              \
	BUILD_ASSERT(!DT_NODE_HAS_STATUS_OKAY(DT_INST_PHANDLE(n, rx_channel)),                     \
		     "Paired RX channel must not be enabled independently");

#define SPID_FD_PAIR_IRQ(n)                                                                        \
	IRQ_CONNECT(DT_IRQN(DT_INST_PHANDLE(n, rx_channel)),                                       \
		    DT_IRQ(DT_INST_PHANDLE(n, rx_channel), priority), spi_ambiq_spid_fd_isr,       \
		    DEVICE_DT_INST_GET(n), 0);                                                     \
	irq_enable(DT_IRQN(DT_INST_PHANDLE(n, rx_channel)));

#define SPI_AMBIQ_SPID_FD_INIT(n)                                                                  \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(n, rx_channel), (SPID_FD_PAIR_ASSERT(n)), ())            \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	static uint8_t spi_ambiq_spid_fd_tx_##n[SPID_FD_DMA_BUFFER_SIZE] __aligned(32);            \
	static uint8_t spi_ambiq_spid_fd_rx_##n[SPID_FD_DMA_BUFFER_SIZE] __aligned(32);            \
	static void spi_ambiq_spid_fd_irq_config_##n(void)                                         \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), spi_ambiq_spid_fd_isr,      \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQN(n));                                                       \
		COND_CODE_1(DT_INST_NODE_HAS_PROP(n, rx_channel), (SPID_FD_PAIR_IRQ(n)), ())       \
	}                                                                                          \
	static struct spi_ambiq_spid_fd_data spi_ambiq_spid_fd_data_##n = {                        \
		SPI_CONTEXT_INIT_LOCK(spi_ambiq_spid_fd_data_##n, ctx),                            \
		SPI_CONTEXT_INIT_SYNC(spi_ambiq_spid_fd_data_##n, ctx),                            \
	};                                                                                         \
	static const struct spi_ambiq_spid_fd_config spi_ambiq_spid_fd_config_##n = {              \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.irq_config = spi_ambiq_spid_fd_irq_config_##n,                                    \
		.module = AM_HAL_IOSFD_WR + (DT_INST_REG_ADDR(n) - IOSLAVEFD0_BASE) /              \
						    (IOSLAVEFD1_BASE - IOSLAVEFD0_BASE),           \
		.paired = DT_INST_NODE_HAS_PROP(n, rx_channel),                                    \
		.tx_buffer = spi_ambiq_spid_fd_tx_##n,                                             \
		.rx_buffer = spi_ambiq_spid_fd_rx_##n,                                             \
	};                                                                                         \
	PM_DEVICE_DT_INST_DEFINE(n, spi_ambiq_spid_fd_pm_action);                                  \
	SPI_DEVICE_DT_INST_DEFINE(n, spi_ambiq_spid_fd_init, PM_DEVICE_DT_INST_GET(n),             \
				  &spi_ambiq_spid_fd_data_##n, &spi_ambiq_spid_fd_config_##n,      \
				  POST_KERNEL, CONFIG_SPI_INIT_PRIORITY, &spi_ambiq_spid_fd_api);

DT_INST_FOREACH_STATUS_OKAY(SPI_AMBIQ_SPID_FD_INIT)
