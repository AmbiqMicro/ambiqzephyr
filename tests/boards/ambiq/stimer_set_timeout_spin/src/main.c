/*
 * Copyright (c) 2026 Ambiq Micro, Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/drivers/timer/system_timer.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>
#include <zephyr/timing/timing.h>
#include <zephyr/ztest.h>

#define STS_CALLS       100
#define STS_FIRST_TICKS 200
#define STS_SLACK_NS    10000ULL
#define STS_SPACING_US  200

static void *sts_setup(void)
{
	k_busy_wait(5 * USEC_PER_SEC);
	timing_init();
	timing_start();
	return NULL;
}

static uint64_t sts_ns(timing_t *t0, timing_t *t1)
{
	return timing_cycles_to_ns(timing_cycles_get(t0, t1));
}

ZTEST(stimer_set_timeout_spin, test_set_timeout_does_not_wait)
{
	uint64_t spaced_worst = 0;
	uint64_t burst_worst = 0;
	uint64_t limit;
	timing_t t0;
	timing_t t1;
	int slow = 0;
	unsigned int key;

	key = irq_lock();

	for (int i = 0; i < STS_CALLS; i++) {
		k_busy_wait(STS_SPACING_US);
		t0 = timing_counter_get();
		sys_clock_set_timeout(STS_FIRST_TICKS - i, false);
		t1 = timing_counter_get();
		spaced_worst = MAX(spaced_worst, sts_ns(&t0, &t1));
	}

	limit = spaced_worst + STS_SLACK_NS;

	for (int i = 0; i < STS_CALLS; i++) {
		uint64_t ns;

		t0 = timing_counter_get();
		sys_clock_set_timeout(STS_FIRST_TICKS - i, false);
		t1 = timing_counter_get();

		ns = sts_ns(&t0, &t1);
		burst_worst = MAX(burst_worst, ns);
		if (ns > limit) {
			slow++;
		}
	}

	sys_clock_set_timeout(1, false);
	irq_unlock(key);
	k_msleep(5);
	timing_stop();

	printk("STS spaced worst %llu ns, back-to-back worst %llu ns, limit %llu ns, %d of %d "
	       "over\n",
	       spaced_worst, burst_worst, limit, slow, STS_CALLS);

	zassert_true(spaced_worst > 0, "the cycle counter did not run");
	zassert_equal(slow, 0,
		      "%d of %d back-to-back sys_clock_set_timeout() calls took over %llu ns "
		      "(worst %llu ns, spaced worst %llu ns)",
		      slow, STS_CALLS, limit, burst_worst, spaced_worst);
}

ZTEST_SUITE(stimer_set_timeout_spin, NULL, sts_setup, NULL, NULL, NULL);
