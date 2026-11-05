<!--
Copyright (c) 2026 Ambiq Micro, Inc.
SPDX-License-Identifier: Apache-2.0
-->

# Apollo5 STIMER system timer test

This app checks the Apollo5 STIMER system timer driver
(`drivers/timer/ambiq_stimer.c`, with HAL
`am_hal_stimer_compare_delta_try_set()`) for six faults of its original
code, and for one case the fixed driver must handle: running out of
comparators (B7). The fix replaces that code, so there is no switch. To reproduce the
faults, build against the pre-change driver file, from the Zephyr tree:

```
c=$(git log -1 --format=%H -- drivers/timer/ambiq_stimer.c)
git show $c~1:drivers/timer/ambiq_stimer.c > drivers/timer/ambiq_stimer.c
# build, flash and read out as below, then put the fixed file back:
git checkout -- drivers/timer/ambiq_stimer.c
```

Defaults: STIMER on the 32.768 kHz crystal (board default
`clk-source = <3>`), tickless kernel, 32768 ticks/s (one STIMER clock per
tick), Zephyr 4.3 (Ambiq `ambiq-stable`).

## The faults

| | Fault | Where | When it happens |
|---|---|---|---|
| B1 | A COMPARE write made before the previous one landed | HAL `am_hal_stimer_compare_delta_set()` before SDK 5.2.0 | A COMPARE write takes 3 STIMER clocks to land. The HAL allowed a second write to the same comparator sooner, which could leave the wrong value. SDK 5.2.0 fixed it by waiting, which is B2. No check of its own here: a wrong value shows up as a B5 lost wake-up. |
| B2 | Busy-wait with interrupts locked | HAL `am_hal_stimer_compare_delta_set()` | A COMPARE write takes 3 STIMER clocks to land. A second write inside that window spins until it passes: up to 3 clocks, about 91 µs at 32768 Hz. The kernel calls `sys_clock_set_timeout()` with its timeout lock held, so interrupts are locked for the whole spin. |
| B3 | Timer interrupts that announce zero ticks | `ambiq_stimer.c`, `sys_clock_set_timeout()` | Any timeout of 4 STIMER clocks or less is handled by pending the interrupt (`am_hal_stimer_int_set()`), which fires before a tick has passed. |
| B4 | Short timeouts re-fire the interrupt | same as B3 | At 32768 ticks/s one tick is 1 clock, below `AM_HAL_STIMER_MIN_DELTA` (4). A 1-tick timeout pends the interrupt, the ISR announces 0 ticks, the kernel asks for 1 tick again, and the ISR re-fires until the tick boundary passes. |
| B5 | Lost wake-ups | `MAX_TICKS` in `ambiq_stimer.c` | At 32768 ticks/s (one clock per tick) `MAX_TICKS` is 0xFFFFFFFE. `sys_clock_set_timeout()` clamps against `(int32_t)MAX_TICKS`, which is -2, so every wait of 2 ticks or more is armed about 36 hours out (about 9 h in the new driver's first version). A thread wakes only when something else makes the timer fire. |
| B6 | A cancelled timeout still wakes the CPU | first version of the non-blocking driver | That version wrote a comparator only when the new deadline was earlier than every armed one. When a timer was stopped or restarted later, the compare for the old deadline stayed armed and fired anyway: one wasted interrupt, and one wake from deep sleep, per cancel. The old driver does not have this fault, because it rewrites COMPARE on every call (and spins, B2). |
| B7 | A deadline dropped when every comparator is busy | non-blocking driver before the fallback | Each comparator is busy for 4 STIMER clocks after a write. If the kernel asks for more new, sooner deadlines than there are comparators inside that window, the last one cannot be written. The kernel only asks again when its first timeout changes, and with `CONFIG_PM=n` idle never asks, so the thread wakes at an older, later deadline. The driver now fires the timer interrupt at once in that case, so the kernel asks again. |

## How each fault is detected

The driver is not modified. The app wraps the two functions between the
kernel and the timer driver at link time (`-Wl,--wrap`, see `CMakeLists.txt`):

- **`sys_clock_announce()`** is called once per STIMER compare interrupt. The
  wrapper counts interrupts and the ones that announce 0 ticks.
- **`sys_clock_set_timeout()`** is timed with the DWT cycle counter
  (`DWT->CYCCNT`). The kernel holds its timeout lock (interrupts locked)
  around this call, so the time measured is interrupt-lock time.

A J-Link detach after flashing can clear `DEMCR.TRCENA` and stop the DWT
counter. So the app busy-waits 3 s after boot, re-enables the counter before every
timed call, and measures the CPU clock until two readings agree within 0.1 %.
If it gets no stable clock, or more than 1 % of calls time as 0 cycles, B2 is
reported as `not measured` and FAIL, never PASS.

Every sleep in the app records its deadline in STIMER counts and how late it
woke up. A **watchdog** on a separate timer (TIMER0 on the LFRC, set up in
each `boards/*.overlay`) checks every 10 ms. Any thread still asleep
50 ms after its deadline is a lost wake-up: the watchdog prints a line, counts
it and wakes the thread so the test can go on. The start-up wait is a busy
loop, so the watchdog is already running at the first timed sleep.

The app runs six phases (default lengths, set with
`CONFIG_STIMER_TEST_PHASE_MS`):

| Phase | Length | Load | Checks |
|---|---|---|---|
| 1 `mixed_load` | 20 s | Five periodic threads: 250 µs, 2 ms, 4 ms, 16 ms, 200 ms, with short CPU work in each | B2, B3, B5 |
| 2 `set_timeout_stress` | 5 s | One `k_timer` restarted back to back at 8 and 6 ticks, so two `sys_clock_set_timeout()` calls land inside the 3-clock write window | B2, B5 |
| 3 `one_tick_sleeps` | 5 s | One thread sleeping 1 tick at a time | B4, B5 |
| 4 `idle_random_sleeps` | 20 s | Three threads sleeping random times (70 % under 1 ms, 25 % 1-20 ms, 5 % 50-200 ms). The CPU idles in between | B5 |
| 5 `cancelled_timeouts` | 5 s | One thread starts a 2 ms `k_timer`, waits 500 µs, then stops it (even loops) or restarts it at 30 ms (odd loops), then sleeps 10 ms. Only the sleep should wake the CPU | B6, B5 |
| 6 `comparator_exhaustion` | 5 s | One thread starts `NUM_COMPARATORS` + 2 `k_timer`s back to back at 100, 95, 90 ... ms, then sleeps 2 ms, then stops them. Every start and the sleep is a new first timeout, all within a few µs | B7 |

The whole run takes about 70 s, including the 3 s start-up wait.

Phase 5 cancels 500 µs after arming. A COMPARE write takes 3 STIMER clocks
(91 µs) to land and cannot be undone inside that window without a wait, so a
cancel within 91 µs of arming can still cost one interrupt on any
non-blocking driver. The test stays clear of that window on purpose.

## Pass/fail limits

Board results, Apollo330mP EVB, GCC, 32 kHz crystal, tickless, 32768 ticks/s
(DWT calibrated to 95.5 MHz). Original code 2026-10-27, fixed driver with
the default 3 comparators 2026-10-29:

| | Pass if | Original code | Fixed driver |
|---|---|---|---|
| B2 | No `sys_clock_set_timeout()` call longer than 20 µs in phases 1 and 2 | FAIL: max 88.8 µs | PASS: max 7.5 µs |
| B3 | Reported only: zero-tick interrupts as a share of all timer interrupts in phase 1 | 41.7 % | 26 % to 45 % |
| B4 | ≤ 1.5 timer interrupts per 1-tick sleep in phase 3 | FAIL: 2.99 | PASS: 1.46 |
| B5 | No lost wake-up in any phase, and no phase 4 wake-up more than 1 ms late | FAIL: 1,513 lost | PASS: 0 lost |
| B6 | ≤ 1.10 timer interrupts per sleep in phase 5 | All 65 sleeps lost | PASS: 1.00 |
| B7 | No lost wake-up in phase 6, and none more than 1 ms late | not run | not run |

In the original code every wait of 2 ticks or more is armed about 36 hours
out (the `MAX_TICKS` cast above), so the watchdog ends each sleep and counts
it as lost. The fixed driver caps `MAX_TICKS` at `INT32_MAX`.

With `CONFIG_AMBIQ_STIMER_NUM_COMPARATORS=2` this test fails B4 (1.63) and
B5 (one wake-up 57 ms late) at 32768 ticks/s. 3 and 4 pass.

B3 is reported, not judged. A deadline 4 clocks or less away pends the
interrupt at once, as in the original code, because the hardware cannot
fire a compare sooner than that. At one clock per tick every 1-tick sleep
takes that path, and the interrupts that arrive before the tick boundary
announce 0 ticks. The share moves from run to run with timing alignment.

The limits are `#define`s at the top of `src/main.c`.

## Before you start

1. You need an ambiqzephyr `ambiq-stable` tree (Zephyr 4.3) with both fix
   patches applied:
   - Zephyr: `drivers/timer/ambiq_stimer.c`
   - hal_ambiq: `am_hal_stimer_compare_delta_try_set()`

   Without the HAL patch the fixed driver does not build on Apollo5.
2. Close any serial terminal (tio, screen) on the EVB console port.
3. Leave `CONFIG_PM=n` (set in `prj.conf`). Deep sleep powers down the debug
   domain and stops the DWT counter.

## Build, flash and read out

With west, from the Zephyr tree:

```
west build -p -b apollo510_evb samples/boards/ambiq/stimer_test
west flash
```

Then read the console at 115200 baud (for example
`tio -b 115200 /dev/cu.usbmodem*`).

Without west, `scripts/run_board.sh` builds with CMake and Ninja, flashes,
and saves the console to `logs/` until `STIMER-TEST DONE`. It flashes with
`west flash` when west is installed and `ZEPHYR_BASE` is inside a west
workspace, and with `JLinkExe` otherwise:

```
export ZEPHYR_BASE=~/code/ambiqzephyr      # the patched tree
export SERIAL=/dev/cu.usbmodem0011600032921
scripts/run_board.sh apollo510_evb
```

With twister, the scenarios in `sample.yaml` are `sample.boards.ambiq.stimer_test`
(board) and `.harness_qemu`.

## Procedure

### 1. Original code: reproduce the faults

1. Build and flash against the pre-change driver file (see the top of this
   page) and wait about a minute for `STIMER-TEST DONE`.
   Expect many `lost wake-up` lines: the watchdog ends each sleep.
2. Check the `SUMMARY` line. Expected:
   `driver=ambiq_stimer ticks_per_s=32768 B2=FAIL B3=INFO B4=FAIL B5=FAIL`

### 2. How to find each fault in the output

Each phase prints one line with all its counters:

```
STIMER-TEST phase=1 name=mixed_load isr=... isr_zero=... zero_pct=... set_calls=... set_mean_cyc=...
  set_max_cyc=... set_max_us=... set_long=... wakes=... early=... late_max_us=... late_over_limit=... lost=...
```

- **B2:** `set_max_us` and `set_long` in phases 1 and 2. On the original code,
  phase 2 shows most calls over 20 µs, because nearly every call lands in the
  previous write's 3-clock window.
- **B3:** phase 1 `isr_zero` and `zero_pct`. Each zero-tick interrupt is a
  full ISR, plus a kernel pass and a new `sys_clock_set_timeout()`, for nothing.
- **B4:** phase 3 `isr` divided by `wakes`, and `isr_zero`. On the original code
  most of those interrupts announce 0 ticks.
- **B5:** `lost` in any phase, the `lost wake-up: thread ...` lines (thread
  name and how late it was), and phase 4 `late_over_limit`.
- **B6:** phase 5 `isr` divided by `wakes`. Each extra interrupt is a compare
  left armed for a timer that was already stopped or moved.
- **B7:** phase 6 `lost` and `late_max_us`. A lost sleep woke at a far
  timer's deadline, or was ended by the watchdog. Interrupts per sleep show
  how many extra interrupts the fallback costs.

The B lines after phase 6 restate each check with its numbers and verdict.

### 3. Fixed driver: confirm

1. Flash the normal build. Expected at 32768 ticks/s:
   `driver=ambiq_stimer ticks_per_s=32768 B2=PASS B3=INFO B4=PASS B5=PASS B6=PASS B7=PASS`,
   with `set_max_us` under about 8 µs and no `lost wake-up` lines. B3 is
   explained under the limits above.
2. Keep both logs. `scripts/run_board.sh` saves them under `logs/`.

## Build check

Built with the Zephyr SDK 0.17.4 GCC on ambiqzephyr `ambiq-stable`, with
the driver fix and the HAL try-set change applied:

- twister: the board scenario builds and runs on apollo330mP_evb at 32768
  ticks/s, and `.harness_qemu` builds.
- The pre-change driver file builds and links with the test.
- `objdump` shows the driver's ISR calling `__wrap_sys_clock_announce` and
  the kernel calling `__wrap_sys_clock_set_timeout`. So the counters see every
  call.
- `.harness_qemu` ran and passed under QEMU (`qemu_cortex_m3`) at 16384
  ticks/s; it has not been rerun at 32768. This checks
  the test itself on a correct timer driver (SysTick): 0 zero-tick interrupts,
  1.00 interrupt per 1-tick sleep, no lost wake-ups, 1.00 interrupt per sleep
  in phase 5. QEMU has no DWT, so that
  scenario sets `CONFIG_STIMER_TEST_REQUIRE_DWT=n` and B2 reports SKIP.

## Files

| File | Purpose |
|---|---|
| `src/main.c` | Test, counters, watchdog, verdicts |
| `CMakeLists.txt` | Link-time wraps |
| `prj.conf` | Tickless, 32768 ticks/s, `CONFIG_PM=n`, counter, hex output |
| `boards/apollo510_evb.overlay`, `boards/apollo510b_evb.overlay`, `boards/apollo510dL_evb.overlay`, `boards/apollo330mP_evb.overlay` | TIMER0 on the LFRC as the watchdog |
| `sample.yaml` | Twister scenarios |
| `scripts/run_board.sh`, `scripts/capture.py` | Build, flash, save console output |
