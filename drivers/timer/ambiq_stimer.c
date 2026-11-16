/*
 * Copyright (c) 2023 Antmicro <www.antmicro.com>
 * Copyright (c) 2025, Ambiq Micro Inc. <www.ambiq.com>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT ambiq_stimer

/**
 * @file
 * @brief Ambiq Apollo STIMER-based sys_clock driver
 *
 */

#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/timer/system_timer.h>
#include <zephyr/sys_clock.h>
#include <zephyr/irq.h>
#include <zephyr/spinlock.h>

/* ambiq-sdk includes */
#include <soc.h>

#define COUNTER_MAX UINT32_MAX

#define CYC_PER_TICK (sys_clock_hw_cycles_per_sec() / CONFIG_SYS_CLOCK_TICKS_PER_SEC)
/* B5: capped at INT32_MAX; at one clock per tick the int32_t clamp went negative */
#define MAX_TICKS    MIN((k_ticks_t)(COUNTER_MAX / CYC_PER_TICK) - 1, (k_ticks_t)INT32_MAX)
#define MAX_CYCLES   (MAX_TICKS * CYC_PER_TICK)
#if defined(AM_HAL_STIMER_MIN_DELTA)
#define MIN_DELAY AM_HAL_STIMER_MIN_DELTA
#else
#define MIN_DELAY 1
#endif

#if defined(CONFIG_SOC_SERIES_APOLLO5X)
#define NUM_CMP            CONFIG_AMBIQ_STIMER_NUM_COMPARATORS
/* Comparator interrupt bits, enable bits and IRQs are contiguous from A */
#define COMPARE_INTERRUPT  (AM_HAL_STIMER_INT_COMPAREA * BIT_MASK(NUM_CMP))
#define COMPARE_CFG_ENABLE (AM_HAL_STIMER_CFG_COMPARE_A_ENABLE * BIT_MASK(NUM_CMP))
#define ACTIVE_INTERRUPT   (AM_HAL_STIMER_INT_COMPAREA << g_cmp_active)
#else
/* A Possible clock glitch could rarely cause the Stimer interrupt to be lost.
 * Set up a backup comparator to handle this case
 */
#define COMPARE_INTERRUPT (AM_HAL_STIMER_INT_COMPAREA | AM_HAL_STIMER_INT_COMPAREB)
#define ACTIVE_INTERRUPT  COMPARE_INTERRUPT
#endif

#define COMPAREA_IRQ (DT_INST_IRQN(0))
#define COMPAREB_IRQ (COMPAREA_IRQ + 1)

#define TIMER_CLKSRC (DT_INST_PROP(0, clk_source))

#if defined(CONFIG_TEST)
const int32_t z_sys_timer_irq_for_test = COMPAREA_IRQ;
#endif

/* Elapsed ticks since the previous kernel tick was announced, It will get accumulated every time
 * stimer_isr is triggered, or sys_clock_set_timeout/sys_clock_elapsed API is called.
 * It will be cleared after sys_clock_announce is called.
 */
static volatile uint32_t g_tick_elapsed;

/* Value of STIMER counter when the previous timer API is called */
static volatile uint32_t g_last_time_stamp;

/* Value of g_last_time_stamp from a whole tick */
static volatile uint32_t g_remainder;

/* Spinlock to sync between Compare ISR and update of Compare register */
static struct k_spinlock g_lock;

#if defined(CONFIG_SOC_SERIES_APOLLO5X)
/* Comparator holding the latest deadline; the only one with its interrupt on */
static uint32_t g_cmp_active;
/* STIMER count each comparator was armed for, and when it was written */
static uint32_t g_cmp_target[NUM_CMP];
static uint32_t g_cmp_written[NUM_CMP];
#define CMP_BUSY_CLOCKS 4U
#endif

static void update_tick_counter_with_now(uint32_t now)
{
	/* unsigned subtraction handles HW wrap modulo 2^32 */
	uint32_t elapsed = now - g_last_time_stamp;

	/* do the sum in 64-bit to avoid wrapping */
	uint64_t total_cycles = (uint64_t)elapsed + (uint64_t)g_remainder;

	/* fold into ticks and keep remainder < CYC_PER_TICK */
	uint32_t dticks = (uint32_t)(total_cycles / (uint64_t)CYC_PER_TICK);

	g_remainder = (uint32_t)(total_cycles % (uint64_t)CYC_PER_TICK);

	/* update state */
	g_last_time_stamp = now;
	g_tick_elapsed += dticks;
}

#if defined(CONFIG_SOC_SERIES_APOLLO5X)
/* B6: make comparator i the active one and silence the others, which hold older
 * deadlines, unless their interrupt is already pending
 */
static void ambiq_stimer_activate(uint32_t i)
{
	uint32_t bit = AM_HAL_STIMER_INT_COMPAREA << i;
	uint32_t pending = am_hal_stimer_int_status_get(false);

	am_hal_stimer_int_disable(COMPARE_INTERRUPT & ~bit & ~pending);
	am_hal_stimer_int_clear(bit);
	am_hal_stimer_int_enable(bit);
	g_cmp_active = i;
}
#endif

static void ambiq_stimer_delta_set(uint32_t ui32Delta, uint32_t now)
{
#if defined(CONFIG_SOC_SERIES_APOLLO5X)
	uint32_t target = now + ui32Delta;

	/* The kernel often asks again for a deadline it set a moment ago. If a
	 * comparator already holds it, switch back to it: no write, no counter read.
	 */
	for (uint32_t i = 0; i < NUM_CMP; i++) {
		if (g_cmp_target[i] == target) {
			if (i != g_cmp_active) {
				ambiq_stimer_activate(i);
			}
			return;
		}
	}

	/* B1, B2: never write or wait on a comparator still landing; use the next.
	 * One still inside its window is skipped without asking the HAL.
	 */
	for (uint32_t n = 0; n < NUM_CMP; n++) {
		uint32_t i = (g_cmp_active + n) % NUM_CMP;

		if ((now - g_cmp_written[i]) < CMP_BUSY_CLOCKS ||
		    am_hal_stimer_compare_delta_try_set(i, ui32Delta, now) ==
			    AM_HAL_STATUS_IN_USE) {
			continue;
		}
		g_cmp_target[i] = target;
		g_cmp_written[i] = now;
		if (i != g_cmp_active) {
			ambiq_stimer_activate(i);
		}
		return;
	}

	/* Every comparator is still landing: if this deadline is sooner than the
	 * active one, fire now so the kernel asks again
	 */
	if ((target - now) < (g_cmp_target[g_cmp_active] - now)) {
		am_hal_stimer_int_set(ACTIVE_INTERRUPT);
	}
#else
	ARG_UNUSED(now);
	am_hal_stimer_compare_delta_set(0, ui32Delta);
	am_hal_stimer_compare_delta_set(1, ui32Delta + 1);
#endif
}

static bool ambiq_stimer_delta_set_ready(void)
{
	/* B5: not used on Apollo5, so an idle call never skips its write */
#if defined(CONFIG_SOC_SERIES_APOLLO4X)
	if (!am_hal_stimer_check_compare_delta_set(0)) {
		return false;
	}
	if (!am_hal_stimer_check_compare_delta_set(1)) {
		return false;
	}
#endif
	return true;
}

void stimer_isr(const void *arg)
{
	ARG_UNUSED(arg);

	uint32_t irq_status = am_hal_stimer_int_status_get(true);

	if (irq_status & COMPARE_INTERRUPT) {
		am_hal_stimer_int_clear(COMPARE_INTERRUPT);

		k_spinlock_key_t key = k_spin_lock(&g_lock);

#if defined(CONFIG_SOC_SERIES_APOLLO5X)
		am_hal_stimer_int_disable(COMPARE_INTERRUPT & ~ACTIVE_INTERRUPT);
#endif

		/* Read current cycle count. */
		uint32_t now = am_hal_stimer_counter_get();

		/*Calculate the elapsed ticks based on the current cycle count*/
		update_tick_counter_with_now(now);

		uint32_t ticks_to_announce = g_tick_elapsed;

		g_tick_elapsed = 0;

		if (!IS_ENABLED(CONFIG_TICKLESS_KERNEL)) {
			uint32_t delta = CYC_PER_TICK < MIN_DELAY ? MIN_DELAY : CYC_PER_TICK;

			ambiq_stimer_delta_set(delta, now);
		}

		k_spin_unlock(&g_lock, key);

		sys_clock_announce(ticks_to_announce);
	} else {
		am_hal_stimer_int_clear(irq_status);
	}
}

void sys_clock_set_timeout(int32_t ticks, bool idle)
{
	if (!IS_ENABLED(CONFIG_TICKLESS_KERNEL)) {
		return;
	}

	/* Adjust the ticks to the range of [1, MAX_TICKS]. */
	ticks = (ticks == K_TICKS_FOREVER) ? MAX_TICKS : ticks;
	ticks = CLAMP(ticks, 1, (int32_t)MAX_TICKS);

	k_spinlock_key_t key = k_spin_lock(&g_lock);
	uint32_t delta;
	uint32_t seen = g_tick_elapsed;

	uint32_t now = am_hal_stimer_counter_get();

	update_tick_counter_with_now(now);

	ticks -= (int32_t)(g_tick_elapsed - seen);

	uint64_t delta_cycles = (uint64_t)MAX(ticks, 0) * (uint64_t)CYC_PER_TICK;

	if (delta_cycles > g_remainder) {
		delta_cycles -= g_remainder;
	} else {
		delta_cycles = MIN_DELAY;
	}
	if (delta_cycles > (uint64_t)MAX_CYCLES) {
		delta_cycles = MAX_CYCLES;
	}
	delta = (uint32_t)MIN(delta_cycles, (uint64_t)UINT32_MAX);

	if (delta <= MIN_DELAY) {
		/*If the delta value is smaller than MIN_DELAY, trigger a interrupt immediately*/
		am_hal_stimer_int_set(COMPARE_INTERRUPT);
	} else if (!idle || ambiq_stimer_delta_set_ready()) {
		ambiq_stimer_delta_set(delta, now);
	}

	k_spin_unlock(&g_lock, key);
}

uint32_t sys_clock_elapsed(void)
{
	if (!IS_ENABLED(CONFIG_TICKLESS_KERNEL)) {
		return 0;
	}

	k_spinlock_key_t key = k_spin_lock(&g_lock);

	uint32_t now = am_hal_stimer_counter_get();

	update_tick_counter_with_now(now);

	uint32_t elapsed = g_tick_elapsed;

	k_spin_unlock(&g_lock, key);

	return elapsed;
}

uint32_t sys_clock_cycle_get_32(void)
{
	return am_hal_stimer_counter_get();
}

#if defined(CONFIG_SOC_SERIES_APOLLO5X)
/* Comparators C onward; A and B are set up below for every part */
#define STIMER_CMP_IRQ_SETUP(i, _)                                                                 \
	NVIC_ClearPendingIRQ(COMPAREA_IRQ + 2 + i);                                                \
	IRQ_CONNECT(COMPAREA_IRQ + 2 + i, 0, stimer_isr, 0, 0);                                    \
	irq_enable(COMPAREA_IRQ + 2 + i)
#endif

static int stimer_init(void)
{
	uint32_t oldCfg;

	oldCfg = am_hal_stimer_config(TIMER_CLKSRC | AM_HAL_STIMER_CFG_FREEZE);
	am_hal_stimer_counter_clear();
	am_hal_stimer_int_disable(0xFFFFFFFF);
	am_hal_stimer_int_clear(0xFFFFFFFF);
#if defined(CONFIG_SOC_SERIES_APOLLO2X)
	am_hal_stimer_config((oldCfg & ~(AM_HAL_STIMER_CFG_FREEZE | AM_REG_CTIMER_STCFG_CLKSEL_M)) |
			     TIMER_CLKSRC | AM_HAL_STIMER_CFG_COMPARE_A_ENABLE |
			     AM_HAL_STIMER_CFG_COMPARE_B_ENABLE);
#elif defined(CONFIG_SOC_SERIES_APOLLO3X)
	am_hal_stimer_config((oldCfg & ~(AM_HAL_STIMER_CFG_FREEZE | CTIMER_STCFG_CLKSEL_Msk)) |
			     TIMER_CLKSRC | AM_HAL_STIMER_CFG_COMPARE_A_ENABLE |
			     AM_HAL_STIMER_CFG_COMPARE_B_ENABLE);
#elif defined(CONFIG_SOC_SERIES_APOLLO4X)
	am_hal_stimer_config((oldCfg & ~(AM_HAL_STIMER_CFG_FREEZE | STIMER_STCFG_CLKSEL_Msk)) |
			     TIMER_CLKSRC | AM_HAL_STIMER_CFG_COMPARE_A_ENABLE |
			     AM_HAL_STIMER_CFG_COMPARE_B_ENABLE);
#elif defined(CONFIG_SOC_SERIES_APOLLO5X)
	/* B2: comparators A to D, so a write never waits for the previous one to land */
	am_hal_stimer_config((oldCfg & ~(AM_HAL_STIMER_CFG_FREEZE | STIMER_STCFG_CLKSEL_Msk)) |
			     TIMER_CLKSRC | COMPARE_CFG_ENABLE);
#endif
	g_last_time_stamp = am_hal_stimer_counter_get();
	g_remainder = 0;
#if defined(CONFIG_SOC_SERIES_APOLLO5X)
	for (uint32_t i = 0; i < NUM_CMP; i++) {
		g_cmp_target[i] = g_last_time_stamp;
		g_cmp_written[i] = g_last_time_stamp - CMP_BUSY_CLOCKS;
	}
#endif

	/* A Possible clock glitch could rarely cause the Stimer interrupt to be lost.
	 * Set up a backup comparator to handle this case
	 */
	NVIC_ClearPendingIRQ(COMPAREA_IRQ);
	IRQ_CONNECT(COMPAREA_IRQ, 0, stimer_isr, 0, 0);
	irq_enable(COMPAREA_IRQ);
	NVIC_ClearPendingIRQ(COMPAREB_IRQ);
	IRQ_CONNECT(COMPAREB_IRQ, 0, stimer_isr, 0, 0);
	irq_enable(COMPAREB_IRQ);
#if defined(CONFIG_SOC_SERIES_APOLLO5X)
	LISTIFY(UTIL_DEC(UTIL_DEC(NUM_CMP)), STIMER_CMP_IRQ_SETUP, (;));
#endif
	am_hal_stimer_int_enable(ACTIVE_INTERRUPT);
	/* Start timer with period CYC_PER_TICK if tickless is not enabled */
	if (!IS_ENABLED(CONFIG_TICKLESS_KERNEL)) {
		ambiq_stimer_delta_set(CYC_PER_TICK, g_last_time_stamp);
	}
	return 0;
}

SYS_INIT(stimer_init, PRE_KERNEL_2, CONFIG_SYSTEM_CLOCK_INIT_PRIORITY);
