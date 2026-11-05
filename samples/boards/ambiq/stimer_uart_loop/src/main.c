/*
 * Copyright (c) 2026 Ambiq Micro, Inc.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Apollo5 STIMER real-world check: UART1 loopback at 3 Mbaud.
 *
 * UART1 sends a counting byte pattern out of its TX pin and reads it back on
 * its RX pin through a jumper (apollo330mP_evb: J8-17 to J8-4). Both
 * directions are interrupt-driven. At 3 Mbaud a byte takes 3.3 us and the
 * receive interrupt fires with 16 of 32 FIFO entries used, so the receiver
 * has about 53 us to answer before the FIFO overruns and bytes are lost.
 *
 * Meanwhile a thread does what protocol code does all the time: start a
 * reply timeout, start a shorter retry timer, cancel it when the reply
 * comes, and wait for the next event. Each step changes the kernel's next
 * deadline, so sys_clock_set_timeout() runs several times within a few
 * microseconds. A system timer that waits out a STIMER COMPARE write with
 * interrupts locked (up to 91 us) makes the receiver miss its 53 us.
 *
 * The test waits for loopback data, then runs 30 s windows and repeats.
 * Output lines start with "UART-LOOP".
 */

#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/printk.h>
#include <soc.h>

#define BAUD             3000000U
#define RUN_MS           30000
#define REPORT_MS        5000
#define FLOWING_PER_S    100000U
#define CHURN_PERIOD_MS  5
#define CHURN_STACK_SIZE 1024
#define CHURN_PRIORITY   5

static const struct device *const uart = DEVICE_DT_GET(DT_NODELABEL(uart1));

struct counts {
	uint32_t rx;       /* bytes received */
	uint32_t tx;       /* bytes queued for sending */
	uint32_t gaps;     /* places where the received sequence jumped */
	uint32_t lost;     /* bytes missing at those places */
	uint32_t overruns; /* receive overrun flags seen */
	uint32_t churns;   /* timer start/cancel/sleep rounds */
};

static struct counts cnt;
static uint8_t tx_next;
static uint8_t rx_expect;
static bool rx_synced;

static void uart_cb(const struct device *dev, void *user_data)
{
	uint8_t buf[32];
	int n;

	ARG_UNUSED(user_data);

	if (uart_err_check(dev) & UART_ERROR_OVERRUN) {
		cnt.overruns++;
		UART1->RSR = 0;
	}

	while ((n = uart_fifo_read(dev, buf, sizeof(buf))) > 0) {
		for (int i = 0; i < n; i++) {
			if (rx_synced && buf[i] != rx_expect) {
				cnt.gaps++;
				cnt.lost += (uint8_t)(buf[i] - rx_expect);
			}
			rx_synced = true;
			rx_expect = buf[i] + 1U;
		}
		cnt.rx += n;
	}

	/* Keep the TX FIFO topped up on every interrupt, so data arrives
	 * continuously: the worst case for the receiver.
	 */
	for (int i = 0; i < sizeof(buf); i++) {
		buf[i] = tx_next + i;
	}
	n = uart_fifo_fill(dev, buf, sizeof(buf));
	if (n > 0) {
		tx_next += n;
		cnt.tx += n;
	}
}

static void snapshot(struct counts *out)
{
	unsigned int key = irq_lock();

	*out = cnt;
	irq_unlock(key);
}

static void resync(void)
{
	unsigned int key = irq_lock();

	rx_synced = false;
	irq_unlock(key);
}

static struct k_timer reply_timeout;
static struct k_timer retry_timer;

static void churn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		k_timer_start(&reply_timeout, K_TICKS(3), K_NO_WAIT);
		k_timer_start(&retry_timer, K_TICKS(2), K_NO_WAIT);
		k_timer_stop(&retry_timer);
		k_sleep(K_MSEC(CHURN_PERIOD_MS));
		cnt.churns++;
	}
}

K_THREAD_STACK_DEFINE(churn_stack, CHURN_STACK_SIZE);
static struct k_thread churn_thread;

/* The fixed driver enables the comparator B interrupt and the original does
 * not. The NVIC is cleared by reset, unlike the STIMER's own registers.
 */
static const char *timer_name(void)
{
	return irq_is_enabled(DT_IRQN(DT_INST(0, ambiq_stimer)) + 1) ? "fixed (compares A-D)"
								     : "original (compare A)";
}

static void uart_start(void)
{
	uint8_t prime[32];
	unsigned int key = irq_lock();

	/* The first uart_irq_tx_enable() would call the callback in a loop
	 * until it disabled TX, which this sender never does. Enabling TX
	 * before the callback is set skips that, and priming the FIFO by hand
	 * starts the TX interrupts.
	 */
	uart_irq_tx_enable(uart);
	uart_irq_callback_user_data_set(uart, uart_cb, NULL);
	for (int i = 0; i < sizeof(prime); i++) {
		prime[i] = tx_next + i;
	}
	int n = uart_fifo_fill(uart, prime, sizeof(prime));

	tx_next += n;
	cnt.tx += n;
	uart_irq_rx_enable(uart);
	irq_unlock(key);
}

static void wait_for_data(void)
{
	struct counts a, b;
	uint32_t quiet_s = 0;

	snapshot(&a);
	while (true) {
		k_msleep(1000);
		snapshot(&b);
		if (b.rx - a.rx >= FLOWING_PER_S) {
			return;
		}
		if ((quiet_s++ % 5) == 0) {
			printk("UART-LOOP waiting for loopback data: fit a jumper from J8-17 "
			       "(P98, UART1 TX) to J8-4 (P99, UART1 RX)\n");
		}
		a = b;
	}
}

static void run_window(uint32_t n)
{
	struct counts base, prev, now;

	resync();
	snapshot(&base);
	prev = base;
	printk("UART-LOOP run=%u start\n", n);

	for (int t = REPORT_MS; t <= RUN_MS; t += REPORT_MS) {
		k_msleep(REPORT_MS);
		snapshot(&now);
		printk("UART-LOOP run=%u t=%ds rx=%u lost=%u gaps=%u overruns=%u churns=%u\n", n,
		       t / 1000, now.rx - prev.rx, now.lost - prev.lost, now.gaps - prev.gaps,
		       now.overruns - prev.overruns, now.churns - prev.churns);
		if (now.rx == prev.rx) {
			printk("UART-LOOP run=%u no data for %d s: jumper removed?\n", n,
			       REPORT_MS / 1000);
			return;
		}
		prev = now;
	}

	uint32_t rx = now.rx - base.rx;
	uint32_t lost = now.lost - base.lost;
	uint32_t gaps = now.gaps - base.gaps;
	uint32_t overruns = now.overruns - base.overruns;
	bool pass = (lost == 0U) && (gaps == 0U) && (overruns == 0U);

	printk("UART-LOOP SUMMARY run=%u timer=%s ticks_per_s=%u rx=%u kB/s=%u lost=%u gaps=%u "
	       "overruns=%u churns=%u RESULT=%s\n",
	       n, timer_name(), CONFIG_SYS_CLOCK_TICKS_PER_SEC, rx, rx / RUN_MS, lost, gaps,
	       overruns, now.churns - base.churns, pass ? "PASS" : "FAIL");
}

int main(void)
{
	printk("\nUART-LOOP start timer=%s ticks_per_s=%u baud=%u run_s=%d churn_ms=%d\n",
	       timer_name(), CONFIG_SYS_CLOCK_TICKS_PER_SEC, BAUD, RUN_MS / 1000, CHURN_PERIOD_MS);

	if (!device_is_ready(uart)) {
		printk("UART-LOOP uart1 not ready\n");
		return 0;
	}

	k_timer_init(&reply_timeout, NULL, NULL);
	k_timer_init(&retry_timer, NULL, NULL);
	uart_start();
	k_thread_create(&churn_thread, churn_stack, K_THREAD_STACK_SIZEOF(churn_stack), churn, NULL,
			NULL, NULL, CHURN_PRIORITY, 0, K_NO_WAIT);

	for (uint32_t n = 1;; n++) {
		wait_for_data();
		run_window(n);
	}

	return 0;
}
