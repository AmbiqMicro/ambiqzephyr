/*
 * Copyright (c) 2025, Ambiq Micro Inc. <www.ambiq.com>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT ambiq_uart

#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/pm.h>
#include <zephyr/pm/policy.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/logging/log.h>
#include <zephyr/cache.h>
#include <stdint.h>

/* ambiq-sdk includes */
#include <soc.h>

#if defined(CONFIG_SOC_SERIES_APOLLO2X)
/* Apollo2 CMSIS headers define UART0/UART1 but do not provide UARTn(). */
#ifndef UARTn
#define UARTn(n) ((UART0_Type *)(UART0_BASE + ((uintptr_t)(n) * (UART1_BASE - UART0_BASE))))
#endif
#endif

LOG_MODULE_REGISTER(uart_ambiq, CONFIG_UART_LOG_LEVEL);

#define UART_AMBIQ_RSR_ERROR_MASK                                                                  \
	(UART0_RSR_FESTAT_Msk | UART0_RSR_PESTAT_Msk | UART0_RSR_BESTAT_Msk | UART0_RSR_OESTAT_Msk)

#define UART_IO_RESUME_DELAY_US 100

#ifdef CONFIG_UART_ASYNC_API
/*
 * TX and RX share one DMA engine. Keep TX on DMA and receive through FIFO
 * interrupts so both directions can run concurrently.
 */
#define UART_AMBIQ_ASYNC_TX_IRQS                                                                   \
	(AM_HAL_UART_INT_TXCMP | AM_HAL_UART_INT_DMACPRIS | AM_HAL_UART_INT_DMAERIS)
#define UART_AMBIQ_ASYNC_RX_IRQS                                                                   \
	(AM_HAL_UART_INT_RX | AM_HAL_UART_INT_RX_TMOUT | AM_HAL_UART_INT_OVER_RUN |                \
	 AM_HAL_UART_INT_BREAK_ERR | AM_HAL_UART_INT_PARITY_ERR | AM_HAL_UART_INT_FRAME_ERR)

struct uart_ambiq_async_tx {
	const uint8_t *buf;
	size_t len;
	int32_t timeout;
	struct k_work_delayable timeout_work;
	bool enabled;
	bool dma_done;
};

struct uart_ambiq_async_rx {
	uint32_t generation; /* Detect an RX restart from a callback. */
	uint8_t *buf;
	size_t len;
	size_t offset;
	size_t counter;
	uint8_t *next_buf;
	size_t next_len;
	int32_t timeout;
	struct k_work_delayable timeout_work;
	bool enabled;
};

struct uart_ambiq_async_data {
	const struct device *uart_dev;
	struct uart_ambiq_async_tx tx;
	struct uart_ambiq_async_rx rx;
	uart_callback_t cb;
	void *user_data;
};
#endif

struct uart_ambiq_config {
	uint32_t base;
	int size;
	int inst_idx;
	uint32_t clk_src;
	const struct pinctrl_dev_config *pincfg;
#if defined(CONFIG_UART_INTERRUPT_DRIVEN) || defined(CONFIG_UART_ASYNC_API)
	void (*irq_config_func)(const struct device *dev);
#endif
};

/* Device data structure */
struct uart_ambiq_data {
	am_hal_uart_config_t hal_cfg;
	struct uart_config uart_cfg;
	void *uart_handler;
#ifdef CONFIG_UART_INTERRUPT_DRIVEN
	volatile bool sw_call_txdrdy;
	uart_irq_callback_user_data_t irq_cb;
	struct k_spinlock irq_cb_lock;
	void *irq_cb_data;
#endif
#ifdef CONFIG_UART_ASYNC_API
	struct uart_ambiq_async_data async;
#endif
#ifdef CONFIG_PM_DEVICE_RUNTIME
	struct k_work pm_put_work;
	const struct device *pm_dev;
	bool pm_put_pending;
#endif
	bool tx_poll_trans_on;
	bool tx_int_trans_on;
};

/*
 * HAL/SoC adapter layer:
 * - Apollo2x uses "old" Ambiq HAL (module index based APIs)
 * - Apollo3x/4x/5x use "new" Ambiq HAL (handle based APIs)
 *
 * Keep all SoC conditionals here to avoid scattering #ifdefs throughout the driver.
 */
static inline uint32_t uart_ambiq_reg_fr_get(const struct uart_ambiq_config *cfg)
{
	return UARTn(cfg->inst_idx)->FR;
}

static inline uint32_t uart_ambiq_reg_rsr_get(const struct uart_ambiq_config *cfg)
{
	return UARTn(cfg->inst_idx)->RSR;
}

static inline uint32_t uart_ambiq_hal_flags_get(const struct device *dev)
{
	struct uart_ambiq_data *data = dev->data;
	uint32_t flag = 0;

#if defined(CONFIG_SOC_SERIES_APOLLO2X)
	const struct uart_ambiq_config *cfg = dev->config;

	ARG_UNUSED(data);
	flag = am_hal_uart_flags_get(cfg->inst_idx);
#else
	am_hal_uart_flags_get(data->uart_handler, &flag);
#endif
	return flag;
}

static inline void uart_ambiq_hal_irq_enable(const struct device *dev, uint32_t mask)
{
	struct uart_ambiq_data *data = dev->data;

#if defined(CONFIG_SOC_SERIES_APOLLO2X)
	const struct uart_ambiq_config *cfg = dev->config;

	ARG_UNUSED(data);
	am_hal_uart_int_enable(cfg->inst_idx, mask);
#else
	am_hal_uart_interrupt_enable(data->uart_handler, mask);
#endif
}

static inline void uart_ambiq_hal_irq_disable(const struct device *dev, uint32_t mask)
{
	struct uart_ambiq_data *data = dev->data;

#if defined(CONFIG_SOC_SERIES_APOLLO2X)
	const struct uart_ambiq_config *cfg = dev->config;

	ARG_UNUSED(data);
	am_hal_uart_int_disable(cfg->inst_idx, mask);
#else
	am_hal_uart_interrupt_disable(data->uart_handler, mask);
#endif
}

static inline uint32_t uart_ambiq_hal_irq_enable_get(const struct device *dev)
{
	struct uart_ambiq_data *data = dev->data;
	uint32_t ier = 0;

#if defined(CONFIG_SOC_SERIES_APOLLO2X)
	const struct uart_ambiq_config *cfg = dev->config;

	ARG_UNUSED(data);
	ier = am_hal_uart_int_enable_get(cfg->inst_idx);
#else
	am_hal_uart_interrupt_enable_get(data->uart_handler, &ier);
#endif
	return ier;
}

static inline uint32_t uart_ambiq_hal_irq_status_get(const struct device *dev, bool enabled_only)
{
	struct uart_ambiq_data *data = dev->data;
	uint32_t status = 0;

#if defined(CONFIG_SOC_SERIES_APOLLO2X)
	const struct uart_ambiq_config *cfg = dev->config;

	ARG_UNUSED(data);
	status = am_hal_uart_int_status_get(cfg->inst_idx, enabled_only);
#else
	am_hal_uart_interrupt_status_get(data->uart_handler, &status, enabled_only);
#endif
	return status;
}

static inline void uart_ambiq_hal_irq_clear(const struct device *dev, uint32_t status)
{
	struct uart_ambiq_data *data = dev->data;

#if defined(CONFIG_SOC_SERIES_APOLLO2X)
	const struct uart_ambiq_config *cfg = dev->config;

	ARG_UNUSED(data);
	am_hal_uart_int_clear(cfg->inst_idx, status);
#else
	am_hal_uart_interrupt_clear(data->uart_handler, status);
#endif
}

static int uart_ambiq_pm_lock(const struct device *dev, bool acquire);

#if defined(CONFIG_PM_DEVICE_RUNTIME) || defined(CONFIG_UART_ASYNC_API)
static void uart_ambiq_pm_busy_clear(const struct device *dev)
{
	const struct uart_ambiq_data *data = dev->data;

#ifdef CONFIG_PM_DEVICE_RUNTIME
	if (data->pm_put_pending) {
		return;
	}
#endif
#ifdef CONFIG_UART_ASYNC_API
	if (data->async.tx.enabled || data->async.rx.enabled) {
		return;
	}
#endif
	pm_device_busy_clear(dev);
}
#endif

#ifdef CONFIG_PM_DEVICE_RUNTIME
static void uart_ambiq_pm_put_work(struct k_work *work)
{
	struct uart_ambiq_data *data = CONTAINER_OF(work, struct uart_ambiq_data, pm_put_work);
	int ret = uart_ambiq_pm_lock(data->pm_dev, false);

	if (ret < 0) {
		LOG_ERR("Failed to release UART PM reference (%d)", ret);
		return;
	}

	unsigned int key = irq_lock();

	/* A new last put may have queued the work again after the handoff. */
	data->pm_put_pending = (k_work_busy_get(work) & K_WORK_QUEUED) != 0;
	uart_ambiq_pm_busy_clear(data->pm_dev);
	irq_unlock(key);
}
#endif

static int uart_ambiq_configure(const struct device *dev, const struct uart_config *cfg)
{
	struct uart_ambiq_data *data = dev->data;
	int ret;

#if defined(CONFIG_SOC_SERIES_APOLLO2X)
	const struct uart_ambiq_config *config = dev->config;
	/* Apollo2 HAL uses a different config struct and API. */
	data->hal_cfg.ui32BaudRate = cfg->baudrate;

	switch (cfg->data_bits) {
	case UART_CFG_DATA_BITS_5:
		data->hal_cfg.ui32DataBits = AM_HAL_UART_DATA_BITS_5;
		break;
	case UART_CFG_DATA_BITS_6:
		data->hal_cfg.ui32DataBits = AM_HAL_UART_DATA_BITS_6;
		break;
	case UART_CFG_DATA_BITS_7:
		data->hal_cfg.ui32DataBits = AM_HAL_UART_DATA_BITS_7;
		break;
	case UART_CFG_DATA_BITS_8:
		data->hal_cfg.ui32DataBits = AM_HAL_UART_DATA_BITS_8;
		break;
	default:
		return -ENOTSUP;
	}

	switch (cfg->stop_bits) {
	case UART_CFG_STOP_BITS_1:
		data->hal_cfg.bTwoStopBits = false;
		break;
	case UART_CFG_STOP_BITS_2:
		data->hal_cfg.bTwoStopBits = true;
		break;
	default:
		return -ENOTSUP;
	}

	switch (cfg->flow_ctrl) {
	case UART_CFG_FLOW_CTRL_NONE:
		data->hal_cfg.ui32FlowCtrl = AM_HAL_UART_FLOW_CTRL_NONE;
		break;
	case UART_CFG_FLOW_CTRL_RTS_CTS:
		data->hal_cfg.ui32FlowCtrl = AM_HAL_UART_FLOW_CTRL_RTS_CTS;
		break;
	default:
		return -ENOTSUP;
	}

	switch (cfg->parity) {
	case UART_CFG_PARITY_NONE:
		data->hal_cfg.ui32Parity = AM_HAL_UART_PARITY_NONE;
		break;
	case UART_CFG_PARITY_EVEN:
		data->hal_cfg.ui32Parity = AM_HAL_UART_PARITY_EVEN;
		break;
	case UART_CFG_PARITY_ODD:
		data->hal_cfg.ui32Parity = AM_HAL_UART_PARITY_ODD;
		break;
	default:
		return -ENOTSUP;
	}

	ret = uart_ambiq_pm_lock(dev, true);
	if (ret < 0) {
		return ret;
	}

	am_hal_uart_config(config->inst_idx, &data->hal_cfg);
	am_hal_uart_fifo_config(config->inst_idx,
				AM_HAL_UART_TX_FIFO_1_2 | AM_HAL_UART_RX_FIFO_1_2);
	(void)uart_ambiq_pm_lock(dev, false);

	data->uart_cfg = *cfg;
	return 0;
#else
	/* Apollo3/4/5 (new HAL) */
#if defined(CONFIG_SOC_SERIES_APOLLO3X)
	data->hal_cfg.ui32FifoLevels =
		AM_HAL_UART_TX_FIFO_1_2 | AM_HAL_UART_RX_FIFO_1_2 | AM_HAL_UART_FIFO_ENABLE;
#else
	data->hal_cfg.eTXFifoLevel = AM_HAL_UART_FIFO_LEVEL_16;
	data->hal_cfg.eRXFifoLevel = AM_HAL_UART_FIFO_LEVEL_16;
#endif
	data->hal_cfg.ui32BaudRate = cfg->baudrate;

#if defined(CONFIG_SOC_SERIES_APOLLO3X)
	switch (cfg->data_bits) {
	case UART_CFG_DATA_BITS_5:
		data->hal_cfg.ui32DataBits = AM_HAL_UART_DATA_BITS_5;
		break;
	case UART_CFG_DATA_BITS_6:
		data->hal_cfg.ui32DataBits = AM_HAL_UART_DATA_BITS_6;
		break;
	case UART_CFG_DATA_BITS_7:
		data->hal_cfg.ui32DataBits = AM_HAL_UART_DATA_BITS_7;
		break;
	case UART_CFG_DATA_BITS_8:
		data->hal_cfg.ui32DataBits = AM_HAL_UART_DATA_BITS_8;
		break;
	default:
		return -ENOTSUP;
	}
#else
	switch (cfg->data_bits) {
	case UART_CFG_DATA_BITS_5:
		data->hal_cfg.eDataBits = AM_HAL_UART_DATA_BITS_5;
		break;
	case UART_CFG_DATA_BITS_6:
		data->hal_cfg.eDataBits = AM_HAL_UART_DATA_BITS_6;
		break;
	case UART_CFG_DATA_BITS_7:
		data->hal_cfg.eDataBits = AM_HAL_UART_DATA_BITS_7;
		break;
	case UART_CFG_DATA_BITS_8:
		data->hal_cfg.eDataBits = AM_HAL_UART_DATA_BITS_8;
		break;
	default:
		return -ENOTSUP;
	}
#endif

#if defined(CONFIG_SOC_SERIES_APOLLO3X)
	switch (cfg->stop_bits) {
	case UART_CFG_STOP_BITS_1:
		data->hal_cfg.ui32StopBits = AM_HAL_UART_ONE_STOP_BIT;
		break;
	case UART_CFG_STOP_BITS_2:
		data->hal_cfg.ui32StopBits = AM_HAL_UART_TWO_STOP_BITS;
		break;
	default:
		return -ENOTSUP;
	}
#else
	switch (cfg->stop_bits) {
	case UART_CFG_STOP_BITS_1:
		data->hal_cfg.eStopBits = AM_HAL_UART_ONE_STOP_BIT;
		break;
	case UART_CFG_STOP_BITS_2:
		data->hal_cfg.eStopBits = AM_HAL_UART_TWO_STOP_BITS;
		break;
	default:
		return -ENOTSUP;
	}
#endif

#if defined(CONFIG_SOC_SERIES_APOLLO3X)
	switch (cfg->flow_ctrl) {
	case UART_CFG_FLOW_CTRL_NONE:
		data->hal_cfg.ui32FlowControl = AM_HAL_UART_FLOW_CTRL_NONE;
		break;
	case UART_CFG_FLOW_CTRL_RTS_CTS:
		data->hal_cfg.ui32FlowControl = AM_HAL_UART_FLOW_CTRL_RTS_CTS;
		break;
	default:
		return -ENOTSUP;
	}
#else
	switch (cfg->flow_ctrl) {
	case UART_CFG_FLOW_CTRL_NONE:
		data->hal_cfg.eFlowControl = AM_HAL_UART_FLOW_CTRL_NONE;
		break;
	case UART_CFG_FLOW_CTRL_RTS_CTS:
		data->hal_cfg.eFlowControl = AM_HAL_UART_FLOW_CTRL_RTS_CTS;
		break;
	default:
		return -ENOTSUP;
	}
#endif

#if defined(CONFIG_SOC_SERIES_APOLLO3X)
	switch (cfg->parity) {
	case UART_CFG_PARITY_NONE:
		data->hal_cfg.ui32Parity = AM_HAL_UART_PARITY_NONE;
		break;
	case UART_CFG_PARITY_EVEN:
		data->hal_cfg.ui32Parity = AM_HAL_UART_PARITY_EVEN;
		break;
	case UART_CFG_PARITY_ODD:
		data->hal_cfg.ui32Parity = AM_HAL_UART_PARITY_ODD;
		break;
	default:
		return -ENOTSUP;
	}
#else
	switch (cfg->parity) {
	case UART_CFG_PARITY_NONE:
		data->hal_cfg.eParity = AM_HAL_UART_PARITY_NONE;
		break;
	case UART_CFG_PARITY_EVEN:
		data->hal_cfg.eParity = AM_HAL_UART_PARITY_EVEN;
		break;
	case UART_CFG_PARITY_ODD:
		data->hal_cfg.eParity = AM_HAL_UART_PARITY_ODD;
		break;
	default:
		return -ENOTSUP;
	}
#endif

#ifdef CONFIG_SOC_SERIES_APOLLO5X
	const struct uart_ambiq_config *config = dev->config;
	switch (config->clk_src) {
	case 0:
#if defined(CONFIG_SOC_APOLLO510L) || defined(CONFIG_SOC_APOLLO330P)
		data->hal_cfg.eClockSrc = AM_HAL_UART_HFCLK_SRC_HFRC_96M;
#else
		data->hal_cfg.eClockSrc = AM_HAL_UART_CLOCK_SRC_HFRC;
#endif
		break;
	case 1:
#if defined(CONFIG_SOC_APOLLO510L) || defined(CONFIG_SOC_APOLLO330P)
		data->hal_cfg.eClockSrc = AM_HAL_UART_HFCLK_SRC_PLLPOSTDIV;
#else
		data->hal_cfg.eClockSrc = AM_HAL_UART_CLOCK_SRC_SYSPLL;
#endif
		break;
	default:
		return -EINVAL;
	}
#endif

	ret = uart_ambiq_pm_lock(dev, true);
	if (ret < 0) {
		return ret;
	}

	ret = am_hal_uart_configure(data->uart_handler, &data->hal_cfg);
	(void)uart_ambiq_pm_lock(dev, false);
	if (ret != AM_HAL_STATUS_SUCCESS) {
		return -EINVAL;
	}

	data->uart_cfg = *cfg;
	return 0;
#endif /* CONFIG_SOC_SERIES_APOLLO2X */
}

#ifdef CONFIG_UART_USE_RUNTIME_CONFIGURE
static int uart_ambiq_config_get(const struct device *dev, struct uart_config *cfg)
{
	struct uart_ambiq_data *data = dev->data;

	*cfg = data->uart_cfg;

	return 0;
}
#endif /* CONFIG_UART_USE_RUNTIME_CONFIGURE */

static bool uart_ambiq_is_readable(const struct device *dev)
{
	const struct uart_ambiq_config *config = dev->config;
	uint32_t flag;

	if (!(UARTn(config->inst_idx)->CR & UART0_CR_UARTEN_Msk) ||
	    !(UARTn(config->inst_idx)->CR & UART0_CR_RXE_Msk)) {
		return false;
	}
	flag = uart_ambiq_hal_flags_get(dev);

	return (flag & UART0_FR_RXFE_Msk) == 0U;
}

static int uart_ambiq_poll_in(const struct device *dev, unsigned char *c)
{
	const struct uart_ambiq_config *config = dev->config;
	struct uart_ambiq_data *data = dev->data;
	uint32_t err;

#ifdef CONFIG_UART_ASYNC_API
	unsigned int key = irq_lock();

	if (data->async.rx.buf != NULL) {
		irq_unlock(key);
		return -EBUSY;
	}
	/* An async RX stop leaves the receiver disabled. */
	UARTn(config->inst_idx)->CR_b.RXE = 1;
#endif
	if (!uart_ambiq_is_readable(dev)) {
#ifdef CONFIG_UART_ASYNC_API
		irq_unlock(key);
#endif
		return -1;
	}

	/* got a character */
#if defined(CONFIG_SOC_SERIES_APOLLO2X)
	ARG_UNUSED(data);
	*c = (unsigned char)(UARTn(config->inst_idx)->DR & UART0_DR_DATA_Msk);
#else
	am_hal_uart_fifo_read(data->uart_handler, c, 1, NULL);
#endif
	err = uart_ambiq_reg_rsr_get(config) & UART_AMBIQ_RSR_ERROR_MASK;
#ifdef CONFIG_UART_ASYNC_API
	irq_unlock(key);
#endif
	return err;
}

static void uart_ambiq_poll_out(const struct device *dev, unsigned char c)
{
	struct uart_ambiq_data *data = dev->data;
	uint32_t flag = 0;
	unsigned int key;

	/* Wait for space in FIFO */
	do {
		flag = uart_ambiq_hal_flags_get(dev);
	} while (flag & UART0_FR_TXFF_Msk);

	key = irq_lock();

#if defined(CONFIG_PM_DEVICE)
	/* If an interrupt transmission is in progress, the pm constraint is already managed by the
	 * call of uart_ambiq_irq_tx_[en|dis]able
	 */
	if (!data->tx_poll_trans_on && !data->tx_int_trans_on) {
		data->tx_poll_trans_on = true;

		uart_ambiq_hal_irq_enable(dev, AM_HAL_UART_INT_TXCMP);
	}
#endif

	/* Send a character */
#if defined(CONFIG_SOC_SERIES_APOLLO2X)
	const struct uart_ambiq_config *config = dev->config;

	ARG_UNUSED(data);
	UARTn(config->inst_idx)->DR = (uint32_t)c;
#else
	am_hal_uart_fifo_write(data->uart_handler, &c, 1, NULL);
#endif

	irq_unlock(key);
}

static int uart_ambiq_err_check(const struct device *dev)
{
	const struct uart_ambiq_config *cfg = dev->config;
	int errors = 0;

#if defined(CONFIG_SOC_SERIES_APOLLO5X)
	if (UARTn(cfg->inst_idx)->RSR & AM_HAL_UART_RSR_OESTAT) {
		errors |= UART_ERROR_OVERRUN;
	}

	if (UARTn(cfg->inst_idx)->RSR & AM_HAL_UART_RSR_BESTAT) {
		errors |= UART_BREAK;
	}

	if (UARTn(cfg->inst_idx)->RSR & AM_HAL_UART_RSR_PESTAT) {
		errors |= UART_ERROR_PARITY;
	}

	if (UARTn(cfg->inst_idx)->RSR & AM_HAL_UART_RSR_FESTAT) {
		errors |= UART_ERROR_FRAMING;
	}
#else
	if (UARTn(cfg->inst_idx)->RSR & UART0_RSR_OESTAT_Msk) {
		errors |= UART_ERROR_OVERRUN;
	}

	if (UARTn(cfg->inst_idx)->RSR & UART0_RSR_BESTAT_Msk) {
		errors |= UART_BREAK;
	}

	if (UARTn(cfg->inst_idx)->RSR & UART0_RSR_PESTAT_Msk) {
		errors |= UART_ERROR_PARITY;
	}

	if (UARTn(cfg->inst_idx)->RSR & UART0_RSR_FESTAT_Msk) {
		errors |= UART_ERROR_FRAMING;
	}
#endif

	return errors;
}

#ifdef CONFIG_UART_INTERRUPT_DRIVEN
static int uart_ambiq_fifo_fill(const struct device *dev, const uint8_t *tx_data, int len)
{
	struct uart_ambiq_data *data = dev->data;
	int num_tx = 0U;
	unsigned int key;

	/* Lock interrupts to prevent nested interrupts or thread switch */
	key = irq_lock();

#if defined(CONFIG_SOC_SERIES_APOLLO2X)
	const struct uart_ambiq_config *cfg = dev->config;

	ARG_UNUSED(data);
	while ((num_tx < len) && ((UARTn(cfg->inst_idx)->FR & UART0_FR_TXFF_Msk) == 0U)) {
		UARTn(cfg->inst_idx)->DR = (uint32_t)tx_data[num_tx];
		num_tx++;
	}
#else
	am_hal_uart_fifo_write(data->uart_handler, (uint8_t *)tx_data, len, &num_tx);
#endif

	irq_unlock(key);

	return num_tx;
}

static int uart_ambiq_fifo_read(const struct device *dev, uint8_t *rx_data, const int len)
{
	struct uart_ambiq_data *data = dev->data;
	int num_rx = 0U;

#if defined(CONFIG_SOC_SERIES_APOLLO2X)
	const struct uart_ambiq_config *cfg = dev->config;

	ARG_UNUSED(data);
	while ((num_rx < len) && ((UARTn(cfg->inst_idx)->FR & UART0_FR_RXFE_Msk) == 0U)) {
		rx_data[num_rx] = (uint8_t)(UARTn(cfg->inst_idx)->DR & UART0_DR_DATA_Msk);
		num_rx++;
	}
#else
	am_hal_uart_fifo_read(data->uart_handler, rx_data, len, &num_rx);
#endif

	return num_rx;
}

static void uart_ambiq_irq_tx_enable(const struct device *dev)
{
	const struct uart_ambiq_config *cfg = dev->config;
	struct uart_ambiq_data *data = dev->data;
	unsigned int key;

	key = irq_lock();
	data->tx_poll_trans_on = false;
	data->tx_int_trans_on = true;

	uart_ambiq_hal_irq_enable(dev, (AM_HAL_UART_INT_TX | AM_HAL_UART_INT_TXCMP));

	irq_unlock(key);

	if (!data->sw_call_txdrdy) {
		return;
	}
	data->sw_call_txdrdy = false;

	/*
	 * Verify if the callback has been registered. Due to HW limitation, the
	 * first TX interrupt should be triggered by the software.
	 *
	 * PL011 TX interrupt is based on a transition through a level, rather
	 * than on the level itself[1]. So that, enable TX interrupt can not
	 * trigger TX interrupt if no data was filled to TX FIFO at the
	 * beginning.
	 *
	 * [1]: PrimeCell UART (PL011) Technical Reference Manual
	 *      functional-overview/interrupts
	 */
	if (!data->irq_cb) {
		return;
	}

	/*
	 * Execute callback while TX interrupt remains enabled. If
	 * uart_fifo_fill() is called with small amounts of data, the 1/8 TX
	 * FIFO threshold may never be reached, and the hardware TX interrupt
	 * will never trigger.
	 */
	while (UARTn(cfg->inst_idx)->IER & AM_HAL_UART_INT_TX) {
		K_SPINLOCK(&data->irq_cb_lock) {
			data->irq_cb(dev, data->irq_cb_data);
		}
	}
}

static void uart_ambiq_irq_tx_disable(const struct device *dev)
{
	struct uart_ambiq_data *data = dev->data;
	unsigned int key;

	key = irq_lock();

	data->sw_call_txdrdy = true;
	uart_ambiq_hal_irq_disable(dev, (AM_HAL_UART_INT_TX | AM_HAL_UART_INT_TXCMP));
	data->tx_int_trans_on = false;

	irq_unlock(key);
}

static int uart_ambiq_irq_tx_complete(const struct device *dev)
{
	const struct uart_ambiq_config *cfg = dev->config;
	uint32_t fr = uart_ambiq_reg_fr_get(cfg);

	/* Check for UART is busy transmitting data. */
	return ((fr & UART0_FR_BUSY_Msk) == 0U);
}

static int uart_ambiq_irq_tx_ready(const struct device *dev)
{
	const struct uart_ambiq_config *cfg = dev->config;
	uint32_t status;
	uint32_t fr;
	uint32_t ier;

	if (!(UARTn(cfg->inst_idx)->CR & UART0_CR_TXE_Msk)) {
		return false;
	}

	/* Check for TX interrupt status is set or TX FIFO is empty. */
	status = uart_ambiq_hal_irq_status_get(dev, false);
	fr = uart_ambiq_reg_fr_get(cfg);
	ier = uart_ambiq_hal_irq_enable_get(dev);

	return ((ier & AM_HAL_UART_INT_TX) &&
		((status & UART0_IES_TXRIS_Msk) || (fr & UART0_FR_TXFE_Msk)));
}

static void uart_ambiq_irq_rx_enable(const struct device *dev)
{
#ifdef CONFIG_UART_ASYNC_API
	const struct uart_ambiq_config *config = dev->config;

	UARTn(config->inst_idx)->CR_b.RXE = 1;
#endif
	uart_ambiq_hal_irq_enable(dev, (AM_HAL_UART_INT_RX | AM_HAL_UART_INT_RX_TMOUT));
}

static void uart_ambiq_irq_rx_disable(const struct device *dev)
{
	uart_ambiq_hal_irq_disable(dev, (AM_HAL_UART_INT_RX | AM_HAL_UART_INT_RX_TMOUT));
}

static int uart_ambiq_irq_rx_ready(const struct device *dev)
{
	const struct uart_ambiq_config *cfg = dev->config;
	uint32_t fr;
	uint32_t ier;

	if (!(UARTn(cfg->inst_idx)->CR & UART0_CR_RXE_Msk)) {
		return false;
	}

	fr = uart_ambiq_reg_fr_get(cfg);
	ier = uart_ambiq_hal_irq_enable_get(dev);
	return ((ier & AM_HAL_UART_INT_RX) && ((fr & UART0_FR_RXFE_Msk) == 0U));
}

static void uart_ambiq_irq_err_enable(const struct device *dev)
{
	/* enable framing, parity, break, and overrun */
	uart_ambiq_hal_irq_enable(dev, (AM_HAL_UART_INT_FRAME_ERR | AM_HAL_UART_INT_PARITY_ERR |
					AM_HAL_UART_INT_BREAK_ERR | AM_HAL_UART_INT_OVER_RUN));
}

static void uart_ambiq_irq_err_disable(const struct device *dev)
{
	uart_ambiq_hal_irq_disable(dev, (AM_HAL_UART_INT_FRAME_ERR | AM_HAL_UART_INT_PARITY_ERR |
					 AM_HAL_UART_INT_BREAK_ERR | AM_HAL_UART_INT_OVER_RUN));
}

static int uart_ambiq_irq_is_pending(const struct device *dev)
{
	return uart_ambiq_irq_rx_ready(dev) || uart_ambiq_irq_tx_ready(dev);
}

static int uart_ambiq_irq_update(const struct device *dev)
{
	return 1;
}

static void uart_ambiq_irq_callback_set(const struct device *dev, uart_irq_callback_user_data_t cb,
					void *cb_data)
{
	struct uart_ambiq_data *data = dev->data;

#if defined(CONFIG_UART_ASYNC_API) && defined(CONFIG_UART_EXCLUSIVE_API_CALLBACKS)
	data->async.cb = NULL;
#endif
	data->irq_cb = cb;
	data->irq_cb_data = cb_data;
}
#endif /* CONFIG_UART_INTERRUPT_DRIVEN */

#ifdef CONFIG_UART_ASYNC_API
static void async_timer_stop(struct k_work_delayable *work);
static void async_user_callback(const struct device *dev, struct uart_event *evt);
static int uart_ambiq_async_tx_abort(const struct device *dev);
static int uart_ambiq_async_rx_disable(const struct device *dev);
static void uart_ambiq_async_rx_read(const struct device *dev);
static void uart_ambiq_async_tx_timeout(struct k_work *work);
static void uart_ambiq_async_rx_timeout(struct k_work *work);
#endif /* CONFIG_UART_ASYNC_API */

static int uart_ambiq_init(const struct device *dev)
{
	const struct uart_ambiq_config *config = dev->config;
	struct uart_ambiq_data *data = dev->data;
	int ret = 0;
	uint32_t status;

#if defined(CONFIG_SOC_SERIES_APOLLO2X)
	ARG_UNUSED(status);
	/* Apollo2 HAL does not use handles and has no power_control API. */
	data->uart_handler = (void *)(uintptr_t)config->inst_idx;
	am_hal_uart_pwrctrl_enable(config->inst_idx);
	am_hal_uart_clock_enable(config->inst_idx);
#else
	if (AM_HAL_STATUS_SUCCESS !=
	    am_hal_uart_initialize(config->inst_idx, &data->uart_handler)) {
		LOG_ERR("Fail to initialize UART\n");
		return -ENXIO;
	}

	status = am_hal_uart_power_control(data->uart_handler, AM_HAL_SYSCTRL_WAKE, false);
	if (status != AM_HAL_STATUS_SUCCESS) {
		LOG_ERR("Fail to power UART: 0x%x\n", status);
		ret = -EIO;
		goto end;
	}
#endif

#ifdef CONFIG_PM_DEVICE_RUNTIME
	data->pm_dev = dev;
	k_work_init(&data->pm_put_work, uart_ambiq_pm_put_work);
#endif

	ret = uart_ambiq_configure(dev, &data->uart_cfg);
	if (ret < 0) {
		LOG_ERR("Fail to config UART\n");
		goto end;
	}

	ret = pinctrl_apply_state(config->pincfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		LOG_ERR("Fail to config UART pins\n");
		goto end;
	}

#if defined(CONFIG_UART_INTERRUPT_DRIVEN) || defined(CONFIG_UART_ASYNC_API)
	config->irq_config_func(dev);
#endif
#ifdef CONFIG_UART_INTERRUPT_DRIVEN
	data->sw_call_txdrdy = true;
#endif

#ifdef CONFIG_UART_ASYNC_API
	data->async.uart_dev = dev;
	k_work_init_delayable(&data->async.tx.timeout_work, uart_ambiq_async_tx_timeout);
	k_work_init_delayable(&data->async.rx.timeout_work, uart_ambiq_async_rx_timeout);
	data->async.rx.len = 0;
	data->async.rx.offset = 0;
#endif

end:
	if (ret < 0) {
#if defined(CONFIG_SOC_SERIES_APOLLO2X)
		am_hal_uart_disable(config->inst_idx);
		am_hal_uart_clock_disable(config->inst_idx);
		am_hal_uart_pwrctrl_disable(config->inst_idx);
#else
		am_hal_uart_deinitialize(data->uart_handler);
#endif
	}
	return ret;
}

#ifdef CONFIG_PM_DEVICE
static int uart_ambiq_pm_action(const struct device *dev, enum pm_device_action action)
{
	const struct uart_ambiq_config *config = dev->config;
	struct uart_ambiq_data *data = dev->data;
#if !defined(CONFIG_SOC_SERIES_APOLLO2X)
	am_hal_sysctrl_power_state_e status;
#endif
	int err;

	switch (action) {
	case PM_DEVICE_ACTION_RESUME:
		/* Set pins to active state */
		err = pinctrl_apply_state(config->pincfg, PINCTRL_STATE_DEFAULT);
		if (err < 0) {
			return err;
		}
		k_busy_wait(UART_IO_RESUME_DELAY_US);
#if !defined(CONFIG_SOC_SERIES_APOLLO2X)
		status = AM_HAL_SYSCTRL_WAKE;
#endif
		break;
	case PM_DEVICE_ACTION_SUSPEND:
#if !defined(CONFIG_SOC_SERIES_APOLLO2X)
		am_hal_uart_tx_flush(data->uart_handler);
#endif
		/* Move pins to sleep state */
		err = pinctrl_apply_state(config->pincfg, PINCTRL_STATE_SLEEP);
		if ((err < 0) && (err != -ENOENT)) {
			/*
			 * If returning -ENOENT, no pins where defined for sleep mode :
			 * Do not output on console (might sleep already) when going to sleep,
			 * "(LP)UART pinctrl sleep state not available"
			 * and don't block PM suspend.
			 * Else return the error.
			 */
			return err;
		}
#if !defined(CONFIG_SOC_SERIES_APOLLO2X)
		status = AM_HAL_SYSCTRL_DEEPSLEEP;
#endif
		break;
	default:
		return -ENOTSUP;
	}

#if defined(CONFIG_SOC_SERIES_APOLLO2X)
	ARG_UNUSED(data);
	if (action == PM_DEVICE_ACTION_RESUME) {
		am_hal_uart_power_on_restore(config->inst_idx);
	} else {
		am_hal_uart_power_off_save(config->inst_idx);
	}
	return 0;
#else
	err = am_hal_uart_power_control(data->uart_handler, status, true);

	if (err != AM_HAL_STATUS_SUCCESS) {
		return -EPERM;
	} else {
		return 0;
	}
#endif
}
#endif /*CONFIG_PM_DEVICE*/

#if defined(CONFIG_UART_INTERRUPT_DRIVEN) || defined(CONFIG_UART_ASYNC_API)
void uart_ambiq_isr(const struct device *dev)
{
	struct uart_ambiq_data *data = dev->data;
#ifdef CONFIG_UART_ASYNC_API
	/* Serialize the status snapshot and async state with API calls from other ISRs. */
	unsigned int key = irq_lock();
#endif
	uint32_t status = uart_ambiq_hal_irq_status_get(dev, false);

	uart_ambiq_hal_irq_clear(dev, status);

	if (status & AM_HAL_UART_INT_TXCMP) {
		if (data->tx_poll_trans_on) {
			/* A poll transmission just completed,
			 * allow system to suspend
			 */
			uart_ambiq_hal_irq_disable(dev, AM_HAL_UART_INT_TXCMP);
			data->tx_poll_trans_on = false;
		}
		/* Transmission was either async or IRQ based,
		 * constraint will be released at the same time TXCMP IT
		 * is disabled
		 */
	}

#ifdef CONFIG_UART_INTERRUPT_DRIVEN
	/* Verify if the callback has been registered */
	if (data->irq_cb) {
		K_SPINLOCK(&data->irq_cb_lock) {
			data->irq_cb(dev, data->irq_cb_data);
		}
	}
#endif /* CONFIG_UART_INTERRUPT_DRIVEN */

#ifdef CONFIG_UART_ASYNC_API
	const struct uart_ambiq_config *config = dev->config;
	struct uart_ambiq_async_tx *tx = &data->async.tx;
	struct uart_ambiq_async_rx *rx = &data->async.rx;
	uint32_t dma_status = status & (AM_HAL_UART_INT_DMACPRIS | AM_HAL_UART_INT_DMAERIS);

	if (tx->enabled) {
		if ((dma_status & AM_HAL_UART_INT_DMAERIS) != 0) {
			uart_ambiq_async_tx_abort(dev);
		} else {
			if (dma_status != 0) {
				/* HAL would treat RX timeout as an abort of the shared TX DMA. */
				am_hal_uart_interrupt_service(data->uart_handler, dma_status);
				tx->dma_done = true;
			}
			/* DMA completion can precede the last byte leaving the UART. */
			if (tx->dma_done && !(uart_ambiq_hal_flags_get(dev) & UART0_FR_BUSY_Msk)) {
				struct uart_event tx_done = {
					.type = UART_TX_DONE,
					.data.tx.buf = data->async.tx.buf,
					.data.tx.len = data->async.tx.len,
				};

				/* The callback may queue another TX; release this one first. */
				uart_ambiq_hal_irq_disable(dev, UART_AMBIQ_ASYNC_TX_IRQS);
				async_timer_stop(&data->async.tx.timeout_work);
				data->async.tx.enabled = false;
				data->tx_int_trans_on = false;
				async_user_callback(dev, &tx_done);
				(void)uart_ambiq_pm_lock(dev, false);
			}
		}
	}
	if (rx->enabled && (status & UART_AMBIQ_ASYNC_RX_IRQS) != 0) {
		int error = uart_ambiq_err_check(dev);
		uint32_t generation = rx->generation;

		if (error != 0) {
			struct uart_event evt = {
				.type = UART_RX_STOPPED,
				.data.rx_stop.reason = error,
				.data.rx_stop.data.buf = rx->buf,
				.data.rx_stop.data.offset = rx->offset,
				.data.rx_stop.data.len = rx->counter,
			};

			UARTn(config->inst_idx)->RSR &= ~UART_AMBIQ_RSR_ERROR_MASK;
			async_user_callback(dev, &evt);
			if (rx->enabled && rx->generation == generation) {
				uart_ambiq_async_rx_disable(dev);
			}
		} else {
			uart_ambiq_async_rx_read(dev);
		}
	}
	irq_unlock(key);
#endif /* CONFIG_UART_ASYNC_API */
}
#endif /* CONFIG_UART_INTERRUPT_DRIVEN */

#if defined(CONFIG_UART_ASYNC_API)
static inline void async_timer_start(struct k_work_delayable *work, int32_t timeout)
{
	if (timeout > 0) {
		k_work_reschedule(work, K_USEC(timeout));
	}
}

static void async_timer_stop(struct k_work_delayable *work)
{
	/* A callback may reschedule the currently running timeout work. */
	if (!(k_work_delayable_busy_get(work) & K_WORK_RUNNING)) {
		k_work_cancel_delayable(work);
	}
}

static void async_user_callback(const struct device *dev, struct uart_event *evt)
{
	const struct uart_ambiq_data *data = dev->data;

	if (data->async.cb) {
		data->async.cb(dev, evt, data->async.user_data);
	}
}

#endif /* CONFIG_UART_ASYNC_API */

static int uart_ambiq_pm_lock(const struct device *dev, bool acquire)
{
	unsigned int key;
	int ret;

	if (acquire) {
		key = irq_lock();
		bool can_wait = !k_is_in_isr() && arch_irq_unlocked(key);

		if (!can_wait && pm_device_runtime_is_enabled(dev)) {
			enum pm_device_state state;

			/* Locked callers can only use the PM core's active fast path. */
			if (pm_device_runtime_usage(dev) <= 0 ||
			    pm_device_state_get(dev, &state) < 0 ||
			    state != PM_DEVICE_STATE_ACTIVE) {
				irq_unlock(key);
				return -EWOULDBLOCK;
			}
		}
		if (can_wait) {
			irq_unlock(key);
		}
		ret = pm_device_runtime_get(dev);
		if (!can_wait) {
			irq_unlock(key);
		}
	} else {
#ifdef CONFIG_PM_DEVICE_RUNTIME
		key = irq_lock();
		/* A last put from a locked thread could wait for the PM semaphore. */
		bool defer = !arch_irq_unlocked(key) && !k_is_in_isr() && !k_is_pre_kernel() &&
			     pm_device_runtime_usage(dev) == 1;

		irq_unlock(key);
		ret = defer ? -EBUSY : pm_device_runtime_put_async(dev, K_NO_WAIT);
		if (ret == -EBUSY && (defer || k_is_in_isr())) {
			struct uart_ambiq_data *data = dev->data;

			/* Prevent runtime PM from being re-enabled before the handoff. */
			key = irq_lock();
			data->pm_put_pending = true;
			pm_device_busy_set(dev);
			ret = k_work_submit(&data->pm_put_work);
			irq_unlock(key);
			if (ret < 0) {
				LOG_ERR("Failed to submit UART PM put work (%d)", ret);
			}
			return ret < 0 ? ret : 0;
		}
#else
		ret = 0;
#endif
	}
	if (ret < 0) {
		return ret;
	}
#ifdef CONFIG_UART_ASYNC_API
	key = irq_lock();
	if (acquire) {
#if defined(CONFIG_SOC_AMBIQ_APOLLO5X_BLE_LP) && defined(CONFIG_SOC_APOLLO510B)
		pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_IDLE, PM_ALL_SUBSTATES);
#endif
		pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);
		pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_DISK, PM_ALL_SUBSTATES);
	} else {
#if defined(CONFIG_SOC_AMBIQ_APOLLO5X_BLE_LP) && defined(CONFIG_SOC_APOLLO510B)
		pm_policy_state_lock_put(PM_STATE_SUSPEND_TO_IDLE, PM_ALL_SUBSTATES);
#endif
		pm_policy_state_lock_put(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);
		pm_policy_state_lock_put(PM_STATE_SUSPEND_TO_DISK, PM_ALL_SUBSTATES);
		uart_ambiq_pm_busy_clear(dev);
	}
	irq_unlock(key);
#endif
	return ret;
}

#ifdef CONFIG_UART_ASYNC_API
static int uart_ambiq_async_callback_set(const struct device *dev, uart_callback_t callback,
					 void *user_data)
{
	struct uart_ambiq_data *data = dev->data;

	unsigned int key = irq_lock();

#if defined(CONFIG_UART_INTERRUPT_DRIVEN) && defined(CONFIG_UART_EXCLUSIVE_API_CALLBACKS)
	data->irq_cb = NULL;
#endif
	data->async.cb = callback;
	data->async.user_data = user_data;
	irq_unlock(key);

	return 0;
}

static int uart_ambiq_async_tx(const struct device *dev, const uint8_t *buf, size_t len,
			       int32_t timeout)
{
	struct uart_ambiq_data *data = dev->data;
	am_hal_uart_transfer_t uart_tx = {0};
	unsigned int key;
	int ret = 0;

	if (buf == NULL || len == 0 || len > AM_HAL_MAX_UART_DMA_SIZE) {
		return -EINVAL;
	}

	ret = uart_ambiq_pm_lock(dev, true);
	if (ret < 0) {
		return ret;
	}

	key = irq_lock();
	if (data->async.tx.enabled) {
		irq_unlock(key);
		(void)uart_ambiq_pm_lock(dev, false);
		LOG_WRN("UART DMA busy");
		return -EBUSY;
	}

#ifdef CONFIG_UART_AMBIQ_HANDLE_CACHE
	if (!buf_in_nocache((uintptr_t)buf, len)) {
		/* Clean Dcache before DMA write */
		sys_cache_data_flush_range((void *)buf, len);
	}
#endif /* CONFIG_UART_AMBIQ_HANDLE_CACHE */

	data->async.tx.buf = buf;
	data->async.tx.len = len;

	uart_tx.eDirection = AM_HAL_UART_TX;
	uart_tx.ui32NumBytes = len;
	uart_tx.pui32TxBuffer = (uint32_t *)buf;

	uart_ambiq_hal_irq_clear(dev, AM_HAL_UART_INT_TXCMP);
	if (am_hal_uart_dma_transfer(data->uart_handler, &uart_tx) != AM_HAL_STATUS_SUCCESS) {
		irq_unlock(key);
		(void)uart_ambiq_pm_lock(dev, false);
		ret = -EIO;
		LOG_ERR("Error starting Tx DMA (%d)", ret);
		return ret;
	}

	data->tx_poll_trans_on = false;
	data->tx_int_trans_on = true;
	data->async.tx.enabled = true;
	pm_device_busy_set(dev);
	data->async.tx.dma_done = false;
	data->async.tx.timeout =
		data->uart_cfg.flow_ctrl == UART_CFG_FLOW_CTRL_NONE ? SYS_FOREVER_US : timeout;
	uart_ambiq_hal_irq_enable(dev, UART_AMBIQ_ASYNC_TX_IRQS);
	async_timer_start(&data->async.tx.timeout_work, data->async.tx.timeout);
	irq_unlock(key);

	return ret;
}

static int uart_ambiq_async_tx_abort(const struct device *dev)
{
	struct uart_ambiq_data *data = dev->data;
	const struct uart_ambiq_config *config = dev->config;
	size_t bytes_sent;

	unsigned int key = irq_lock();

	if (!data->async.tx.enabled) {
		irq_unlock(key);
		return -EFAULT;
	}
	async_timer_stop(&data->async.tx.timeout_work);
	/* Stop DMA before sampling COUNT; HAL abort clears it. */
	UARTn(config->inst_idx)->DCR = 0;
	bytes_sent = data->async.tx.len - UARTn(config->inst_idx)->COUNT_b.TOTCOUNT;
	am_hal_uart_tx_abort(data->uart_handler);
	uart_ambiq_hal_irq_disable(dev, UART_AMBIQ_ASYNC_TX_IRQS);
	data->async.tx.enabled = false;
	data->tx_int_trans_on = false;

	struct uart_event tx_aborted = {
		.type = UART_TX_ABORTED,
		.data.tx.buf = data->async.tx.buf,
		.data.tx.len = bytes_sent,
	};
	async_user_callback(dev, &tx_aborted);
	irq_unlock(key);
	(void)uart_ambiq_pm_lock(dev, false);

	return 0;
}

static void uart_ambiq_async_tx_timeout(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct uart_ambiq_async_tx *tx =
		CONTAINER_OF(dwork, struct uart_ambiq_async_tx, timeout_work);
	struct uart_ambiq_async_data *async = CONTAINER_OF(tx, struct uart_ambiq_async_data, tx);
	unsigned int key = irq_lock();

	/* A canceled handler may still run after a callback has started another TX. */
	if (tx->enabled && tx->timeout > 0 &&
	    k_work_delayable_remaining_get(&tx->timeout_work) == 0) {
		uart_ambiq_async_tx_abort(async->uart_dev);
		LOG_DBG("tx: async timeout");
	}
	irq_unlock(key);
}

static void uart_ambiq_async_rx_callback(const struct device *dev);

static int uart_ambiq_async_rx_disable(const struct device *dev)
{
	const struct uart_ambiq_config *config = dev->config;
	struct uart_ambiq_data *data = dev->data;
	struct uart_event disabled_event = {.type = UART_RX_DISABLED};
	unsigned int key = irq_lock();
	uint32_t received;

	if (!data->async.rx.enabled) {
		irq_unlock(key);
		return -EFAULT;
	}

	/*
	 * HAL RX abort also stops TX DMA. Freeze RX and drain its FIFO directly,
	 * then release the buffers before allowing RX to restart.
	 */
	data->async.rx.enabled = false;
	UARTn(config->inst_idx)->CR_b.RXE = 0;
	uart_ambiq_hal_irq_disable(dev, UART_AMBIQ_ASYNC_RX_IRQS);
	async_timer_stop(&data->async.rx.timeout_work);

	am_hal_uart_fifo_read(data->uart_handler,
			      data->async.rx.buf + data->async.rx.offset + data->async.rx.counter,
			      data->async.rx.len - data->async.rx.offset - data->async.rx.counter,
			      &received);
	data->async.rx.counter += received;
	uart_ambiq_async_rx_callback(dev);

	/* Release current buffer event */
	struct uart_event rel_event = {
		.type = UART_RX_BUF_RELEASED,
		.data.rx_buf.buf = data->async.rx.buf,
	};
	async_user_callback(dev, &rel_event);

	data->async.rx.len = 0;
	data->async.rx.counter = 0;
	data->async.rx.offset = 0;

	if (data->async.rx.next_buf) {
		/* Release next buffer event */
		struct uart_event next_rel_event = {
			.type = UART_RX_BUF_RELEASED,
			.data.rx_buf.buf = data->async.rx.next_buf,
		};
		async_user_callback(dev, &next_rel_event);
		data->async.rx.next_buf = NULL;
		data->async.rx.next_len = 0;
	}

	data->async.rx.buf = NULL;
	async_user_callback(dev, &disabled_event);
	irq_unlock(key);
	(void)uart_ambiq_pm_lock(dev, false);

	LOG_DBG("rx: disabled");

	return 0;
}

static void uart_ambiq_async_rx_callback(const struct device *dev)
{
	struct uart_ambiq_data *data = dev->data;
	struct uart_ambiq_async_data *async = &data->async;
	size_t total_rx = async->rx.offset + async->rx.counter;
	uint32_t generation = async->rx.generation;

	if (total_rx > async->rx.offset) {
		struct uart_event rdy_event = {
			.type = UART_RX_RDY,
			.data.rx.buf = async->rx.buf,
			.data.rx.len = async->rx.counter,
			.data.rx.offset = async->rx.offset,
		};

		/* Publish progress before a callback can disable RX and flush it again. */
		async->rx.offset = total_rx;
		async->rx.counter = 0;
		async_user_callback(dev, &rdy_event);
	}

	if (!async->rx.enabled || async->rx.generation != generation || total_rx != async->rx.len) {
		return;
	}

	if (async->rx.next_buf) {
		async->rx.offset = 0;

		struct uart_event rel_event = {
			.type = UART_RX_BUF_RELEASED,
			.data.rx_buf.buf = async->rx.buf,
		};

		async->rx.buf = async->rx.next_buf;
		async->rx.len = async->rx.next_len;

		async->rx.next_buf = NULL;
		async->rx.next_len = 0;
		async_user_callback(dev, &rel_event);
		if (!async->rx.enabled || async->rx.generation != generation) {
			return;
		}
		struct uart_event req_event = {
			.type = UART_RX_BUF_REQUEST,
		};
		async_user_callback(dev, &req_event);

	} else {
		uart_ambiq_async_rx_disable(dev);
	}
}

static void uart_ambiq_async_rx_read(const struct device *dev)
{
	struct uart_ambiq_data *data = dev->data;
	struct uart_ambiq_async_rx *rx = &data->async.rx;
	uint32_t generation = rx->generation;
	uint32_t received;

	while (rx->enabled && rx->generation == generation) {
		am_hal_uart_fifo_read(data->uart_handler, rx->buf + rx->offset + rx->counter,
				      rx->len - rx->offset - rx->counter, &received);
		if (received == 0) {
			return;
		}
		rx->counter += received;
		if (rx->offset + rx->counter == rx->len || rx->timeout == 0) {
			uart_ambiq_async_rx_callback(dev);
		} else {
			async_timer_start(&rx->timeout_work, rx->timeout);
			return;
		}
	}
}

static int uart_ambiq_async_rx_enable(const struct device *dev, uint8_t *buf, size_t len,
				      int32_t timeout)
{
	const struct uart_ambiq_config *config = dev->config;
	struct uart_ambiq_data *data = dev->data;
	int ret = 0;

	if (buf == NULL || len == 0) {
		return -EINVAL;
	}
	ret = uart_ambiq_pm_lock(dev, true);
	if (ret < 0) {
		return ret;
	}
	unsigned int key = irq_lock();

	if (data->async.rx.buf != NULL) {
		irq_unlock(key);
		(void)uart_ambiq_pm_lock(dev, false);
		LOG_WRN("RX was already enabled");
		return -EBUSY;
	}

	/* Discard stale bytes and error flags before starting a new RX session. */
	UARTn(config->inst_idx)->CR_b.RXE = 0;
	am_hal_uart_rx_fifo_drain(data->uart_handler);
	UARTn(config->inst_idx)->RSR &= ~UART_AMBIQ_RSR_ERROR_MASK;
	data->async.rx.enabled = true;
	pm_device_busy_set(dev);
	data->async.rx.buf = buf;
	data->async.rx.len = len;
	data->async.rx.timeout = timeout;

	data->async.rx.generation++;
	uart_ambiq_hal_irq_clear(dev, UART_AMBIQ_ASYNC_RX_IRQS);
	UARTn(config->inst_idx)->CR_b.RXE = 1;
	uart_ambiq_hal_irq_enable(dev, UART_AMBIQ_ASYNC_RX_IRQS);

	struct uart_event buf_req = {
		.type = UART_RX_BUF_REQUEST,
	};

	async_user_callback(dev, &buf_req);

	irq_unlock(key);

	LOG_DBG("async rx enabled");

	return ret;
}

static int uart_ambiq_async_rx_buf_rsp(const struct device *dev, uint8_t *buf, size_t len)
{
	struct uart_ambiq_data *data = dev->data;
	unsigned int key;
	int ret = 0;

	if (buf == NULL || len == 0) {
		return -EINVAL;
	}
	LOG_DBG("replace buffer (%d)", len);

	key = irq_lock();
	if (data->async.rx.next_buf != NULL) {
		ret = -EBUSY;
	} else if (!data->async.rx.enabled) {
		ret = -EACCES;
	} else {
		data->async.rx.next_buf = buf;
		data->async.rx.next_len = len;
	}

	irq_unlock(key);

	return ret;
}

static void uart_ambiq_async_rx_timeout(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct uart_ambiq_async_rx *rx =
		CONTAINER_OF(dwork, struct uart_ambiq_async_rx, timeout_work);
	struct uart_ambiq_async_data *async = CONTAINER_OF(rx, struct uart_ambiq_async_data, rx);
	unsigned int key = irq_lock();

	/* A new byte restarts the idle timeout. */
	uart_ambiq_async_rx_read(async->uart_dev);
	if (rx->enabled && rx->timeout > 0 &&
	    k_work_delayable_remaining_get(&rx->timeout_work) == 0) {
		uart_ambiq_async_rx_callback(async->uart_dev);
	}
	irq_unlock(key);
}

#endif /* CONFIG_UART_ASYNC_API */

/**
 * @brief Ambiq UART driver API.
 *
 * Asynchronous TX and RX hold runtime PM references while active. RX remains
 * powered until reception is disabled. Applications using polling or
 * interrupt-driven I/O must keep the device active while accessing it.
 */
static DEVICE_API(uart, uart_ambiq_driver_api) = {
	.poll_in = uart_ambiq_poll_in,
	.poll_out = uart_ambiq_poll_out,
	.err_check = uart_ambiq_err_check,
#ifdef CONFIG_UART_USE_RUNTIME_CONFIGURE
	.configure = uart_ambiq_configure,
	.config_get = uart_ambiq_config_get,
#endif
#ifdef CONFIG_UART_INTERRUPT_DRIVEN
	.fifo_fill = uart_ambiq_fifo_fill,
	.fifo_read = uart_ambiq_fifo_read,
	.irq_tx_enable = uart_ambiq_irq_tx_enable,
	.irq_tx_disable = uart_ambiq_irq_tx_disable,
	.irq_tx_ready = uart_ambiq_irq_tx_ready,
	.irq_rx_enable = uart_ambiq_irq_rx_enable,
	.irq_rx_disable = uart_ambiq_irq_rx_disable,
	.irq_tx_complete = uart_ambiq_irq_tx_complete,
	.irq_rx_ready = uart_ambiq_irq_rx_ready,
	.irq_err_enable = uart_ambiq_irq_err_enable,
	.irq_err_disable = uart_ambiq_irq_err_disable,
	.irq_is_pending = uart_ambiq_irq_is_pending,
	.irq_update = uart_ambiq_irq_update,
	.irq_callback_set = uart_ambiq_irq_callback_set,
#endif /* CONFIG_UART_INTERRUPT_DRIVEN */
#ifdef CONFIG_UART_ASYNC_API
	.callback_set = uart_ambiq_async_callback_set,
	.tx = uart_ambiq_async_tx,
	.tx_abort = uart_ambiq_async_tx_abort,
	.rx_enable = uart_ambiq_async_rx_enable,
	.rx_buf_rsp = uart_ambiq_async_rx_buf_rsp,
	.rx_disable = uart_ambiq_async_rx_disable,
#endif /* CONFIG_UART_ASYNC_API */
};

#define UART_AMBIQ_DECLARE_CFG(n, IRQ_FUNC_INIT)                                                   \
	static const struct uart_ambiq_config uart_ambiq_cfg_##n = {                               \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.size = DT_INST_REG_SIZE(n),                                                       \
		.inst_idx = (DT_INST_REG_ADDR(n) - UART0_BASE) / (UART1_BASE - UART0_BASE),        \
		.clk_src = DT_INST_PROP(n, clk_src),                                               \
		.pincfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                       \
		IRQ_FUNC_INIT}

#if defined(CONFIG_UART_INTERRUPT_DRIVEN) || defined(CONFIG_UART_ASYNC_API)
#define UART_AMBIQ_CONFIG_FUNC(n)                                                                  \
	static void uart_ambiq_irq_config_func_##n(const struct device *dev)                       \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), uart_ambiq_isr,             \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}
#define UART_AMBIQ_IRQ_CFG_FUNC_INIT(n) .irq_config_func = uart_ambiq_irq_config_func_##n
#define UART_AMBIQ_INIT_CFG(n)          UART_AMBIQ_DECLARE_CFG(n, UART_AMBIQ_IRQ_CFG_FUNC_INIT(n))
#else
#define UART_AMBIQ_CONFIG_FUNC(n)
#define UART_AMBIQ_IRQ_CFG_FUNC_INIT
#define UART_AMBIQ_INIT_CFG(n) UART_AMBIQ_DECLARE_CFG(n, UART_AMBIQ_IRQ_CFG_FUNC_INIT)
#endif /* CONFIG_UART_INTERRUPT_DRIVEN */

#define UART_AMBIQ_INIT(n)                                                                         \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	static struct uart_ambiq_data uart_ambiq_data_##n = {                                      \
		.uart_cfg =                                                                        \
			{                                                                          \
				.baudrate = DT_INST_PROP(n, current_speed),                        \
				.parity = UART_CFG_PARITY_NONE,                                    \
				.stop_bits = UART_CFG_STOP_BITS_1,                                 \
				.data_bits = UART_CFG_DATA_BITS_8,                                 \
				.flow_ctrl = DT_INST_PROP(n, hw_flow_control)                      \
						     ? UART_CFG_FLOW_CTRL_RTS_CTS                  \
						     : UART_CFG_FLOW_CTRL_NONE,                    \
			},                                                                         \
	};                                                                                         \
	static const struct uart_ambiq_config uart_ambiq_cfg_##n;                                  \
	PM_DEVICE_DT_INST_DEFINE(n, uart_ambiq_pm_action);                                         \
	DEVICE_DT_INST_DEFINE(n, uart_ambiq_init, PM_DEVICE_DT_INST_GET(n), &uart_ambiq_data_##n,  \
			      &uart_ambiq_cfg_##n, PRE_KERNEL_1, CONFIG_SERIAL_INIT_PRIORITY,      \
			      &uart_ambiq_driver_api);                                             \
	UART_AMBIQ_CONFIG_FUNC(n)                                                                  \
	UART_AMBIQ_INIT_CFG(n);

DT_INST_FOREACH_STATUS_OKAY(UART_AMBIQ_INIT)

#if defined(CONFIG_PM) && !defined(CONFIG_SOC_SERIES_APOLLO2X)
#define UART_AMBIQ_DEV(n) DEVICE_DT_INST_GET(n),

static const struct device *const uart_ambiq_devs[] = {DT_INST_FOREACH_STATUS_OKAY(UART_AMBIQ_DEV)};

static void uart_ambiq_pm_state_entry(enum pm_state state)
{
	if ((state == PM_STATE_RUNTIME_IDLE) || (state == PM_STATE_SUSPEND_TO_IDLE)) {
		return;
	}

	for (size_t i = 0; i < ARRAY_SIZE(uart_ambiq_devs); i++) {
		const struct device *dev = uart_ambiq_devs[i];
		struct uart_ambiq_data *data = dev->data;
#ifdef CONFIG_PM_DEVICE
		enum pm_device_state pm_state;

		if ((pm_device_state_get(dev, &pm_state) == 0) &&
		    (pm_state != PM_DEVICE_STATE_ACTIVE)) {
			continue;
		}
#endif

		if (device_is_ready(dev) && (data->uart_handler != NULL)) {
			am_hal_uart_tx_flush(data->uart_handler);
		}
	}
}

static struct pm_notifier uart_ambiq_pm_notifier = {
	.state_entry = uart_ambiq_pm_state_entry,
};

static int uart_ambiq_pm_notifier_init(void)
{
	pm_notifier_register(&uart_ambiq_pm_notifier);

	return 0;
}

SYS_INIT(uart_ambiq_pm_notifier_init, PRE_KERNEL_2, 0);
#endif
