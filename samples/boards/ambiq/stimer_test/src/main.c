/*
 * Copyright (c) 2026 Ambiq Micro, Inc.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Apollo5 STIMER system timer test.
 *
 * Checks drivers/timer/ambiq_stimer.c for faults of its original Apollo5
 * code. Built against the pre-change file, it reproduces them:
 *
 *   B1  A COMPARE write made before the previous one landed. No direct
 *       check: a wrong compare value shows up as a B5 lost wake-up.
 *   B2  sys_clock_set_timeout() busy-waits in am_hal_stimer_compare_delta_set()
 *       with interrupts locked, for up to 3 STIMER clocks (about 91 us).
 *   B3  Timer interrupts that announce zero ticks. Reported, not judged:
 *       the driver fires short deadlines at once on purpose.
 *   B4  Timeouts under the HAL's 4-clock minimum pend the interrupt with
 *       STMINTSET, so the ISR re-fires until the tick passes.
 *   B5  Lost wake-ups at 32768 ticks/s.
 *   B6  A cancelled or restarted timeout still fires its compare and wakes
 *       the CPU for nothing (first version of the non-blocking driver).
 *   B7  More new, sooner deadlines inside one COMPARE write than there are
 *       comparators. A driver that drops the last one wakes late.
 *
 * The driver is not modified. The kernel/driver boundary is wrapped at link
 * time (see CMakeLists.txt):
 *   sys_clock_announce()    is called once per STIMER compare interrupt, so
 *                           it counts interrupts and zero-tick interrupts;
 *   sys_clock_set_timeout() is timed with the DWT cycle counter. The kernel
 *                           calls it with interrupts locked, so its duration
 *                           is interrupt-lock time.
 * Lost wake-ups are caught by a watchdog on a separate timer (TIMER0 on the
 * LFRC) that wakes any thread still asleep 50 ms after its deadline.
 *
 * Output lines start with "STIMER-TEST". The last two are SUMMARY and DONE.
 */

#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys_clock.h>
#include <zephyr/drivers/counter.h>
#include <cmsis_core.h>

/* ---- Pass/fail limits ---- */

/* B2: longest sys_clock_set_timeout() call. The old driver can wait up to
 * 3 STIMER clocks (91 us); the fixed driver measured 3.8-7.3 us on the EVB.
 */
#define B2_SET_TIMEOUT_MAX_US    20U
/* B4: timer interrupts per 1-tick sleep, x100. One is the ideal. */
#define B4_ISR_PER_WAKE_MAX_X100 150U
/* B5: no thread may need the watchdog, and in the idle phase no wake-up
 * may be later than this.
 */
#define B5_LATE_MAX_US           1000U
/* B6: timer interrupts per sleep when each sleep follows a cancelled or
 * restarted timer, x100. One is the ideal.
 */
#define B6_ISR_PER_WAKE_MAX_X100 110U
/* B6: how long the timer runs before it is cancelled. Longer than a COMPARE
 * write (3 STIMER clocks, 91 us), which a driver cannot undo without waiting.
 */
#define B6_CANCEL_AFTER_US       500U

/* B7: far timers started back to back before each 2 ms sleep, two more than
 * the driver has comparators.
 */
#if defined(CONFIG_AMBIQ_STIMER_NUM_COMPARATORS)
#define B7_FAR_TIMERS (CONFIG_AMBIQ_STIMER_NUM_COMPARATORS + 2)
#else
#define B7_FAR_TIMERS 5
#endif

/* Watchdog: period, and how late a sleeper must be before it is woken. */
#define WDT_PERIOD_US   10000U
#define RESCUE_AFTER_MS 50U

#define PHASE_MS CONFIG_STIMER_TEST_PHASE_MS

#define CYC_PER_TICK (sys_clock_hw_cycles_per_sec() / CONFIG_SYS_CLOCK_TICKS_PER_SEC)

#if defined(CONFIG_AMBIQ_STIMER_TIMER)
#define DRIVER_NAME "ambiq_stimer"
#define DRIVER_FILE "ambiq_stimer.c"
#else
#define DRIVER_NAME "other"
#define DRIVER_FILE "not an Ambiq STIMER driver"
#endif

/* ---- DWT cycle counter ---- */

static uint32_t cpu_hz;
static uint32_t dwt_rearms;

/* A debugger can clear DEMCR.TRCENA when it detaches after flashing, which
 * stops DWT->CYCCNT. Re-arm the counter whenever that has happened.
 */
static inline void dwt_ensure(void)
{
	if (!(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) ||
	    !(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk)) {
		CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
		DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
		dwt_rearms++;
	}
}

/* Plausible CPU clock range. A reading outside it means DWT was stopped
 * for part of the measurement.
 */
#define CPU_HZ_MIN 10000000U
#define CPU_HZ_MAX 1000000000U

/* CPU clock against the system timer over 0.25 s. 0 if DWT does not count. */
static uint32_t cpu_hz_measure(void)
{
	uint32_t span = sys_clock_hw_cycles_per_sec() / 4U;
	uint32_t c0 = k_cycle_get_32();

	while (k_cycle_get_32() == c0) {
	}
	c0 = k_cycle_get_32();
	dwt_ensure();
	uint32_t rearms = dwt_rearms;
	uint32_t d0 = DWT->CYCCNT;

	while (k_cycle_get_32() - c0 < span) {
		dwt_ensure();
	}
	if (dwt_rearms != rearms) {
		/* The counter stopped during the measurement. */
		return 0U;
	}
	return (DWT->CYCCNT - d0) * 4U;
}

/* Repeat until two readings in a row agree within 0.1 % and are plausible.
 * 0 if that never happens (no DWT, or it keeps being stopped).
 */
static uint32_t cpu_hz_calibrate(void)
{
	uint32_t prev = 0U;

	for (int i = 0; i < 20; i++) {
		uint32_t hz = cpu_hz_measure();

		if (hz >= CPU_HZ_MIN && hz <= CPU_HZ_MAX && prev != 0U &&
		    (uint32_t)abs((int32_t)(hz - prev)) <= prev / 1000U) {
			return hz;
		}
		prev = hz;
	}
	return 0U;
}

/* ---- Kernel/driver boundary, wrapped at link time ---- */

struct timer_stats {
	uint32_t isr;       /* timer interrupts (sys_clock_announce calls) */
	uint32_t isr_zero;  /* of those, announcing zero ticks */
	uint32_t set_calls; /* sys_clock_set_timeout calls */
	uint32_t set_long;  /* calls longer than B2_SET_TIMEOUT_MAX_US */
	uint32_t set_zero;  /* calls timed as 0 cycles: DWT was not counting */
	uint32_t set_max;   /* longest call, CPU cycles */
	uint64_t set_sum;   /* total, CPU cycles */
};

static struct timer_stats ts;
static uint32_t set_long_cyc = UINT32_MAX;

void __real_sys_clock_announce(int32_t ticks);
void __real_sys_clock_set_timeout(int32_t ticks, bool idle);

void __wrap_sys_clock_announce(int32_t ticks)
{
	unsigned int key = irq_lock();

	ts.isr++;
	ts.isr_zero += (ticks == 0);
	irq_unlock(key);

	__real_sys_clock_announce(ticks);
}

void __wrap_sys_clock_set_timeout(int32_t ticks, bool idle)
{
	dwt_ensure();

	uint32_t c0 = DWT->CYCCNT;

	__real_sys_clock_set_timeout(ticks, idle);

	uint32_t d = DWT->CYCCNT - c0;
	unsigned int key = irq_lock();

	ts.set_calls++;
	ts.set_sum += d;
	ts.set_max = MAX(ts.set_max, d);
	ts.set_long += (d > set_long_cyc);
	ts.set_zero += (d == 0U);
	irq_unlock(key);
}

/* ---- Watched sleeps ---- */

#define MAX_SLOTS 8

struct slot {
	k_tid_t tid;
	const char *name;
	volatile uint32_t deadline; /* STIMER count */
	volatile bool sleeping;
	volatile bool rescued;
};

struct wake_stats {
	uint32_t wakes;
	uint32_t early;
	uint32_t late;     /* later than B5_LATE_MAX_US */
	uint32_t late_max; /* STIMER clocks */
	uint32_t lost;     /* woken by the watchdog */
};

static struct slot slots[MAX_SLOTS];
static struct wake_stats wk;

/* STIMER count at uptime tick 0, so tick T starts at tick0_cyc + T * CYC_PER_TICK. */
static uint32_t tick0_cyc;
static uint32_t late_limit_cyc;
static uint32_t rescue_cyc;

static void tick0_measure(void)
{
	uint32_t best = UINT32_MAX;

	for (int i = 0; i < 64; i++) {
		unsigned int key = irq_lock();
		uint32_t c = k_cycle_get_32();
		uint32_t t = (uint32_t)k_uptime_ticks();

		irq_unlock(key);
		best = MIN(best, c - t * CYC_PER_TICK);
		k_busy_wait(7);
	}
	tick0_cyc = best;
}

static struct slot *slot_claim(const char *name)
{
	unsigned int key = irq_lock();

	for (int i = 0; i < MAX_SLOTS; i++) {
		if (slots[i].tid == NULL) {
			slots[i].name = name;
			slots[i].sleeping = false;
			slots[i].tid = k_current_get();
			irq_unlock(key);
			return &slots[i];
		}
	}
	irq_unlock(key);
	k_panic();
	return NULL;
}

static void slot_release(struct slot *s)
{
	s->sleeping = false;
	s->tid = NULL;
}

/* Sleep until uptime tick abs and record how the wake-up went. */
static void watch_sleep_until(struct slot *s, int64_t abs)
{
	s->deadline = tick0_cyc + (uint32_t)abs * CYC_PER_TICK;
	s->rescued = false;
	compiler_barrier();
	s->sleeping = true;

	k_sleep(K_TIMEOUT_ABS_TICKS(abs));

	s->sleeping = false;
	compiler_barrier();

	int32_t late = (int32_t)(k_cycle_get_32() - s->deadline);
	unsigned int key = irq_lock();

	wk.wakes++;
	if (s->rescued) {
		wk.lost++;
	} else if (late < 0) {
		wk.early++;
	} else {
		wk.late_max = MAX(wk.late_max, (uint32_t)late);
		wk.late += ((uint32_t)late > late_limit_cyc);
	}
	irq_unlock(key);
}

static void watch_sleep_ticks(struct slot *s, uint32_t ticks)
{
	watch_sleep_until(s, k_uptime_ticks() + ticks);
}

/* ---- Watchdog on an independent timer ---- */

#define WDT_NODE DT_ALIAS(stimer_test_wdt)

#if DT_NODE_HAS_STATUS_OKAY(WDT_NODE)
static const struct device *const wdt = DEVICE_DT_GET(WDT_NODE);
#else
static const struct device *const wdt;
#endif

static struct counter_alarm_cfg wdt_alarm;
static volatile uint32_t wdt_beats;

static void wdt_cb(const struct device *dev, uint8_t chan, uint32_t ticks, void *user_data)
{
	ARG_UNUSED(ticks);
	ARG_UNUSED(user_data);

	uint32_t now = k_cycle_get_32();

	wdt_beats++;
	for (int i = 0; i < MAX_SLOTS; i++) {
		struct slot *s = &slots[i];

		if (s->tid != NULL && s->sleeping && !s->rescued &&
		    (int32_t)(now - s->deadline) > (int32_t)rescue_cyc) {
			s->rescued = true;
			printk("STIMER-TEST lost wake-up: thread %s still asleep %u us after its "
			       "deadline, woken by the watchdog\n",
			       s->name,
			       (uint32_t)(((uint64_t)(now - s->deadline) * 1000000U) /
					  sys_clock_hw_cycles_per_sec()));
			k_wakeup(s->tid);
		}
	}
	(void)counter_set_channel_alarm(dev, chan, &wdt_alarm);
}

static bool wdt_start(void)
{
	if (wdt == NULL || !device_is_ready(wdt)) {
		return false;
	}
	wdt_alarm.ticks = MAX(1U, counter_us_to_ticks(wdt, WDT_PERIOD_US));
	wdt_alarm.callback = wdt_cb;
	wdt_alarm.flags = 0;
	if (counter_start(wdt) != 0 || counter_set_channel_alarm(wdt, 0, &wdt_alarm) != 0) {
		return false;
	}
	return true;
}

/* ---- Phases ---- */

static volatile bool stop;
static uint32_t rng = 0x2545F491U;

static uint32_t rnd(uint32_t *state)
{
	uint32_t x = *state;

	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	*state = x;
	return x;
}

struct phase_result {
	struct timer_stats ts;
	struct wake_stats wk;
};

static void phase_begin(int n, const char *name)
{
	unsigned int key = irq_lock();

	memset(&ts, 0, sizeof(ts));
	memset(&wk, 0, sizeof(wk));
	irq_unlock(key);
	stop = false;
	printk("STIMER-TEST phase=%d name=%s start uptime_ms=%u\n", n, name,
	       (uint32_t)k_uptime_get());
}

static void us_fmt(char *buf, size_t len, uint32_t cyc)
{
	if (cpu_hz == 0U) {
		snprintk(buf, len, "n/a");
		return;
	}
	uint32_t ns = (uint32_t)(((uint64_t)cyc * 1000000000U) / cpu_hz);

	snprintk(buf, len, "%u.%u", ns / 1000U, (ns % 1000U) / 100U);
}

static void phase_end(int n, const char *name, struct phase_result *r)
{
	unsigned int key = irq_lock();

	r->ts = ts;
	r->wk = wk;
	irq_unlock(key);

	uint32_t zero_x100 =
		r->ts.isr ? (uint32_t)((uint64_t)r->ts.isr_zero * 10000U / r->ts.isr) : 0U;
	uint32_t set_mean = r->ts.set_calls ? (uint32_t)(r->ts.set_sum / r->ts.set_calls) : 0U;
	uint32_t late_us =
		(uint32_t)(((uint64_t)r->wk.late_max * 1000000U) / sys_clock_hw_cycles_per_sec());
	char max_us[16];

	us_fmt(max_us, sizeof(max_us), r->ts.set_max);
	printk("STIMER-TEST phase=%d name=%s isr=%u isr_zero=%u zero_pct=%u.%02u "
	       "set_calls=%u set_mean_cyc=%u set_max_cyc=%u set_max_us=%s set_long=%u set_zero=%u "
	       "wakes=%u early=%u late_max_us=%u late_over_limit=%u lost=%u\n",
	       n, name, r->ts.isr, r->ts.isr_zero, zero_x100 / 100U, zero_x100 % 100U,
	       r->ts.set_calls, set_mean, r->ts.set_max, max_us, r->ts.set_long, r->ts.set_zero,
	       r->wk.wakes, r->wk.early, late_us, r->wk.late, r->wk.lost);
}

/* Wait out a phase on a watched sleep, so a lost wake-up of main shows too. */
static void phase_wait(struct slot *main_slot, uint32_t ms)
{
	watch_sleep_until(main_slot, k_uptime_ticks() + k_ms_to_ticks_ceil64(ms));
}

#define NUM_WORKERS  5
#define WORKER_STACK 1024

K_THREAD_STACK_ARRAY_DEFINE(worker_stacks, NUM_WORKERS, WORKER_STACK);
static struct k_thread workers[NUM_WORKERS];

/* Phase 1: a wearable-like mix of periodic threads, from 250 us to 200 ms. */
struct load {
	const char *name;
	uint32_t period_us;
	uint32_t work_us;
	int prio;
};

static const struct load p1_load[NUM_WORKERS] = {
	{"fifo_250us", 250, 15, 1},     {"imu_2ms", 2000, 100, 2},      {"ppg_4ms", 4000, 200, 3},
	{"audio_16ms", 16000, 1000, 4}, {"ml_200ms", 200000, 10000, 5},
};

static void periodic_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	const struct load *l = p1;
	struct slot *s = slot_claim(l->name);
	int64_t period = MAX(1, (int64_t)k_us_to_ticks_ceil64(l->period_us));
	int64_t next = k_uptime_ticks() + period;

	while (!stop) {
		watch_sleep_until(s, next);
		k_busy_wait(l->work_us);
		next += period;

		int64_t now = k_uptime_ticks();

		if (next <= now) {
			next = now + 1;
		}
	}
	slot_release(s);
}

/* Phase 4: threads that sleep for random times and leave the CPU idle. */
static void random_sleeper(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p3);

	uint32_t seed = (uint32_t)(uintptr_t)p2;
	struct slot *s = slot_claim(p1);

	while (!stop) {
		uint32_t r = rnd(&seed);
		uint32_t pick = r % 100U;
		uint32_t ticks;

		if (pick < 70U) {
			/* 1 to 16 ticks: under 1 ms, often under the 4-clock minimum */
			ticks = 1U + (r >> 8) % 16U;
		} else if (pick < 95U) {
			/* 1 to 20 ms */
			ticks = (uint32_t)k_ms_to_ticks_ceil32(1U + (r >> 8) % 20U);
		} else {
			/* 50 to 200 ms */
			ticks = (uint32_t)k_ms_to_ticks_ceil32(50U + (r >> 8) % 151U);
		}
		watch_sleep_ticks(s, ticks);
	}
	slot_release(s);
}

static void workers_start_periodic(void)
{
	for (int i = 0; i < NUM_WORKERS; i++) {
		k_thread_create(&workers[i], worker_stacks[i], WORKER_STACK, periodic_thread,
				(void *)&p1_load[i], NULL, NULL, p1_load[i].prio, 0, K_NO_WAIT);
	}
}

static const char *const sleeper_names[] = {"sleeper_a", "sleeper_b", "sleeper_c"};

static void workers_start_sleepers(void)
{
	for (int i = 0; i < ARRAY_SIZE(sleeper_names); i++) {
		k_thread_create(&workers[i], worker_stacks[i], WORKER_STACK, random_sleeper,
				(void *)sleeper_names[i], (void *)(uintptr_t)rnd(&rng), NULL, 1 + i,
				0, K_NO_WAIT);
	}
}

static void workers_join(int n)
{
	stop = true;
	for (int i = 0; i < n; i++) {
		k_thread_join(&workers[i], K_FOREVER);
	}
}

static struct k_timer stress_timer;

/* Phase 2: restart a timer back to back, alternating 8 and 6 ticks. Each
 * restart makes it the next timeout, so the kernel calls
 * sys_clock_set_timeout() twice per loop, within one STIMER clock.
 */
static void set_timeout_stress(uint32_t ms)
{
	uint32_t end = k_cycle_get_32() + (uint32_t)k_ms_to_cyc_ceil32(ms);

	k_timer_init(&stress_timer, NULL, NULL);
	while ((int32_t)(k_cycle_get_32() - end) < 0) {
		k_timer_start(&stress_timer, K_TICKS(8), K_NO_WAIT);
		k_timer_start(&stress_timer, K_TICKS(6), K_NO_WAIT);
	}
	k_timer_stop(&stress_timer);
}

static struct k_timer cancel_timer;

/* Phase 5: arm a 2 ms timer, then cancel it (even loops) or restart it at
 * 30 ms (odd loops) before it fires, then sleep 10 ms. Only the sleep should
 * wake the CPU: one timer interrupt per loop.
 */
static void cancelled_timeouts(struct slot *s, uint32_t ms)
{
	uint32_t end = k_cycle_get_32() + (uint32_t)k_ms_to_cyc_ceil32(ms);
	uint32_t sleep_ticks = k_ms_to_ticks_ceil32(10U);

	k_timer_init(&cancel_timer, NULL, NULL);
	for (uint32_t n = 0; (int32_t)(k_cycle_get_32() - end) < 0; n++) {
		k_timer_start(&cancel_timer, K_MSEC(2), K_NO_WAIT);
		k_busy_wait(B6_CANCEL_AFTER_US);
		if ((n & 1U) == 0U) {
			k_timer_stop(&cancel_timer);
		} else {
			k_timer_start(&cancel_timer, K_MSEC(30), K_NO_WAIT);
		}
		watch_sleep_ticks(s, sleep_ticks);
	}
	k_timer_stop(&cancel_timer);
}

static struct k_timer far_timers[B7_FAR_TIMERS];

/* Phase 6: start the far timers at 100, 95, 90 ... ms, then sleep 2 ms. Each
 * start and the sleep is the new first timeout, so the kernel calls
 * sys_clock_set_timeout() B7_FAR_TIMERS + 1 times within a few
 * microseconds, well inside one COMPARE write. Stopping them afterwards
 * adds more calls before the next loop.
 */
static void comparator_exhaustion(struct slot *s, uint32_t ms)
{
	uint32_t end = k_cycle_get_32() + (uint32_t)k_ms_to_cyc_ceil32(ms);
	uint32_t sleep_ticks = k_ms_to_ticks_ceil32(2U);

	for (int i = 0; i < B7_FAR_TIMERS; i++) {
		k_timer_init(&far_timers[i], NULL, NULL);
	}
	while ((int32_t)(k_cycle_get_32() - end) < 0) {
		for (int i = 0; i < B7_FAR_TIMERS; i++) {
			k_timer_start(&far_timers[i], K_MSEC(100 - 5 * i), K_NO_WAIT);
		}
		watch_sleep_ticks(s, sleep_ticks);
		for (int i = 0; i < B7_FAR_TIMERS; i++) {
			k_timer_stop(&far_timers[i]);
		}
	}
}

/* Phase 3: back-to-back 1-tick sleeps. */
static void short_sleeps(struct slot *s, uint32_t ms)
{
	uint32_t end = k_cycle_get_32() + (uint32_t)k_ms_to_cyc_ceil32(ms);

	while ((int32_t)(k_cycle_get_32() - end) < 0) {
		watch_sleep_ticks(s, 1);
	}
}

static const char *verdict(bool pass)
{
	return pass ? "PASS" : "FAIL";
}

int main(void)
{
	struct phase_result r1, r2, r3, r4, r5, r6;
	bool have_wdt;

	/* Give the debugger time to detach after flashing: a detach can clear
	 * DEMCR.TRCENA and stop the DWT counter.
	 */
	k_busy_wait(3000U * USEC_PER_MSEC);
	dwt_ensure();
	cpu_hz = cpu_hz_calibrate();
	if (cpu_hz != 0U) {
		set_long_cyc = (uint32_t)(((uint64_t)cpu_hz * B2_SET_TIMEOUT_MAX_US) / 1000000U);
	}
	late_limit_cyc =
		(uint32_t)(((uint64_t)sys_clock_hw_cycles_per_sec() * B5_LATE_MAX_US) / 1000000U);
	rescue_cyc =
		(uint32_t)(((uint64_t)sys_clock_hw_cycles_per_sec() * RESCUE_AFTER_MS) / 1000U);
	tick0_measure();
	have_wdt = wdt_start();

	struct slot *main_slot = slot_claim("main");

	printk("\nSTIMER-TEST start driver=%s (%s) ticks_per_s=%u hw_cyc_per_s=%u "
	       "cyc_per_tick=%u cpu_hz=%u watchdog=%s phase_ms=%u\n",
	       DRIVER_NAME, DRIVER_FILE, CONFIG_SYS_CLOCK_TICKS_PER_SEC,
	       sys_clock_hw_cycles_per_sec(), CYC_PER_TICK, cpu_hz, have_wdt ? "timer" : "none",
	       PHASE_MS);
	printk("STIMER-TEST limits B2_set_max_us<=%u B4_isr_per_wake<=%u.%02u "
	       "B5_lost=0,late_us<=%u B6_isr_per_wake<=%u.%02u\n",
	       B2_SET_TIMEOUT_MAX_US, B4_ISR_PER_WAKE_MAX_X100 / 100U,
	       B4_ISR_PER_WAKE_MAX_X100 % 100U, B5_LATE_MAX_US, B6_ISR_PER_WAKE_MAX_X100 / 100U,
	       B6_ISR_PER_WAKE_MAX_X100 % 100U);
	if (cpu_hz == 0U) {
		printk("STIMER-TEST DWT cycle counter gave no stable CPU clock: B2 not measured\n");
	}
	if (!have_wdt) {
		printk("STIMER-TEST no watchdog timer: a lost wake-up shows only as a hang\n");
	}

	phase_begin(1, "mixed_load");
	workers_start_periodic();
	phase_wait(main_slot, PHASE_MS);
	workers_join(NUM_WORKERS);
	phase_end(1, "mixed_load", &r1);

	phase_begin(2, "set_timeout_stress");
	set_timeout_stress(PHASE_MS / 4U);
	phase_end(2, "set_timeout_stress", &r2);

	phase_begin(3, "one_tick_sleeps");
	short_sleeps(main_slot, PHASE_MS / 4U);
	phase_end(3, "one_tick_sleeps", &r3);

	phase_begin(4, "idle_random_sleeps");
	workers_start_sleepers();
	phase_wait(main_slot, PHASE_MS);
	workers_join(ARRAY_SIZE(sleeper_names));
	phase_end(4, "idle_random_sleeps", &r4);

	phase_begin(5, "cancelled_timeouts");
	cancelled_timeouts(main_slot, PHASE_MS / 4U);
	phase_end(5, "cancelled_timeouts", &r5);

	phase_begin(6, "comparator_exhaustion");
	comparator_exhaustion(main_slot, PHASE_MS / 4U);
	phase_end(6, "comparator_exhaustion", &r6);

	/* B3: share of zero-tick interrupts under the mixed load, x100. */
	uint32_t b3_x100 =
		r1.ts.isr ? (uint32_t)((uint64_t)r1.ts.isr_zero * 10000U / r1.ts.isr) : 0U;
	/* B2: no set_timeout call over the limit, in phases 1 and 2. The timing
	 * is valid only with a calibrated CPU clock, calls measured, and no more
	 * than 1 % of them timed as 0 cycles (DWT stopped).
	 */
	uint32_t b2_calls = r1.ts.set_calls + r2.ts.set_calls;
	uint32_t b2_zero = r1.ts.set_zero + r2.ts.set_zero;
	bool b2_valid = cpu_hz != 0U && b2_calls > 0U && (uint64_t)b2_zero * 100U <= b2_calls;
	bool b2 = b2_valid && r1.ts.set_long == 0U && r2.ts.set_long == 0U;
	const char *b2_text =
		b2_valid ? verdict(b2)
			 : (IS_ENABLED(CONFIG_STIMER_TEST_REQUIRE_DWT) ? "FAIL" : "SKIP");
	/* B4: interrupts per 1-tick sleep. */
	uint32_t ipw_x100 =
		r3.wk.wakes ? (uint32_t)((uint64_t)r3.ts.isr * 100U / r3.wk.wakes) : UINT32_MAX;
	bool b4 = ipw_x100 <= B4_ISR_PER_WAKE_MAX_X100;
	/* B5: no lost wake-up in any phase, none late in the idle phase. */
	uint32_t lost = r1.wk.lost + r2.wk.lost + r3.wk.lost + r4.wk.lost + r5.wk.lost;
	bool b5 = lost == 0U && r4.wk.late == 0U;
	/* B6: interrupts per sleep after a cancelled or restarted timer. */
	uint32_t b6_x100 =
		r5.wk.wakes ? (uint32_t)((uint64_t)r5.ts.isr * 100U / r5.wk.wakes) : UINT32_MAX;
	bool b6 = b6_x100 <= B6_ISR_PER_WAKE_MAX_X100;
	/* B7: no lost or late wake-up when the comparators run out. */
	uint32_t b7_late_us =
		(uint32_t)(((uint64_t)r6.wk.late_max * 1000000U) / sys_clock_hw_cycles_per_sec());
	uint32_t b7_ipw_x100 =
		r6.wk.wakes ? (uint32_t)((uint64_t)r6.ts.isr * 100U / r6.wk.wakes) : UINT32_MAX;
	bool b7 = r6.wk.wakes > 0U && r6.wk.lost == 0U && r6.wk.late == 0U;

	if (!b2_valid) {
		printk("STIMER-TEST B2 set_timeout_irq_lock: not measured (cpu_hz=%u, %u of %u "
		       "calls timed as 0 cycles) %s\n",
		       cpu_hz, b2_zero, b2_calls, b2_text);
	} else {
		char m1[16], m2[16];

		us_fmt(m1, sizeof(m1), r1.ts.set_max);
		us_fmt(m2, sizeof(m2), r2.ts.set_max);
		printk("STIMER-TEST B2 set_timeout_irq_lock: max %s us (mixed), %s us (stress), "
		       "%u calls over %u us %s\n",
		       m1, m2, r1.ts.set_long + r2.ts.set_long, B2_SET_TIMEOUT_MAX_US, verdict(b2));
	}
	printk("STIMER-TEST B3 zero_tick_isr: %u of %u timer interrupts (%u.%02u%%) INFO\n",
	       r1.ts.isr_zero, r1.ts.isr, b3_x100 / 100U, b3_x100 % 100U);
	printk("STIMER-TEST B4 short_timeout_refire: %u.%02u interrupts per 1-tick sleep "
	       "(%u isr, %u zero-tick, %u sleeps; limit %u.%02u) %s\n",
	       ipw_x100 / 100U, ipw_x100 % 100U, r3.ts.isr, r3.ts.isr_zero, r3.wk.wakes,
	       B4_ISR_PER_WAKE_MAX_X100 / 100U, B4_ISR_PER_WAKE_MAX_X100 % 100U, verdict(b4));
	printk("STIMER-TEST B5 lost_wakeup: %u lost, %u idle wake-ups over %u us %s\n", lost,
	       r4.wk.late, B5_LATE_MAX_US, verdict(b5));
	printk("STIMER-TEST B6 cancelled_timeout_wake: %u.%02u interrupts per sleep "
	       "(%u isr, %u sleeps; limit %u.%02u) %s\n",
	       b6_x100 / 100U, b6_x100 % 100U, r5.ts.isr, r5.wk.wakes,
	       B6_ISR_PER_WAKE_MAX_X100 / 100U, B6_ISR_PER_WAKE_MAX_X100 % 100U, verdict(b6));

	printk("STIMER-TEST B7 comparator_exhaustion: %u far timers per sleep, %u sleeps, "
	       "%u lost, %u over %u us, worst %u us late, %u.%02u interrupts per sleep %s\n",
	       B7_FAR_TIMERS, r6.wk.wakes, r6.wk.lost, r6.wk.late, B5_LATE_MAX_US, b7_late_us,
	       b7_ipw_x100 / 100U, b7_ipw_x100 % 100U, verdict(b7));

	printk("STIMER-TEST SUMMARY driver=%s ticks_per_s=%u B2=%s B3=INFO B4=%s B5=%s B6=%s "
	       "B7=%s dwt_rearms=%u watchdog_beats=%u\n",
	       DRIVER_NAME, CONFIG_SYS_CLOCK_TICKS_PER_SEC, b2_text, verdict(b4), verdict(b5),
	       verdict(b6), verdict(b7), dwt_rearms, wdt_beats);
	printk("STIMER-TEST DONE\n");
	return 0;
}
