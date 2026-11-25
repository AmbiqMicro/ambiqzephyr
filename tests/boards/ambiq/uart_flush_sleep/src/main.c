/*
 * Copyright (c) 2026 Ambiq Micro, Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/pm/pm.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include <soc.h>

#define UFS_UART     ((UART0_Type *)DT_REG_ADDR(DT_CHOSEN(zephyr_console)))
#define UFS_S2RAM    DT_NODELABEL(suspend_to_ram)
#define UFS_S2RAM_US (DT_PROP(UFS_S2RAM, min_residency_us) + DT_PROP(UFS_S2RAM, exit_latency_us))
#define UFS_SLEEP_MS (DIV_ROUND_UP(UFS_S2RAM_US, USEC_PER_MSEC) + 1)
#define UFS_LINES    200

static atomic_t deep_entries;
static atomic_t busy_entries;
static atomic_t first_busy_fr;

static void ufs_state_entry(enum pm_state state)
{
	uint32_t fr;

	if ((state != PM_STATE_SUSPEND_TO_RAM) && (state != PM_STATE_SUSPEND_TO_DISK)) {
		return;
	}

	atomic_inc(&deep_entries);
	fr = UFS_UART->FR;
	if (((fr & UART0_FR_BUSY_Msk) != 0U) || ((fr & UART0_FR_TXFE_Msk) == 0U)) {
		if (atomic_inc(&busy_entries) == 0) {
			atomic_set(&first_busy_fr, (atomic_val_t)fr);
		}
	}
}

static struct pm_notifier ufs_notifier = {
	.state_entry = ufs_state_entry,
};

static void *ufs_setup(void)
{
	k_busy_wait(5 * USEC_PER_SEC);
	pm_notifier_register(&ufs_notifier);
	return NULL;
}

ZTEST(uart_flush_sleep, test_uart_idle_at_deep_sleep_entry)
{
	atomic_set(&deep_entries, 0);
	atomic_set(&busy_entries, 0);

	for (int i = 1; i <= UFS_LINES; i++) {
		printk("UFS %04d ABCDEFGHIJKLMNOPQRSTUV\n", i);
		k_msleep(UFS_SLEEP_MS);
	}

	pm_notifier_unregister(&ufs_notifier);

	printk("UFS sleep %d ms, deep entries %ld, entries with UART busy %ld (first FR 0x%lx)\n",
	       UFS_SLEEP_MS, (long)atomic_get(&deep_entries), (long)atomic_get(&busy_entries),
	       (long)atomic_get(&first_busy_fr));

	zassert_true(atomic_get(&deep_entries) > 0, "deep sleep was never entered");
	zassert_equal(atomic_get(&busy_entries), 0,
		      "%ld of %ld deep sleep entries began with the UART still transmitting",
		      (long)atomic_get(&busy_entries), (long)atomic_get(&deep_entries));
}

ZTEST_SUITE(uart_flush_sleep, NULL, ufs_setup, NULL, NULL, NULL);
