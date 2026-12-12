# Matrix scan-rate measurements

Measurements of how fast RMK's plain `Matrix` scans, and where the CPU time goes, on a real keyboard. Taken in
December 2026 on branch `t3/matrix-scan-rate` (RMK) with tom-split branch `matrix-scan-rate`, and, for the
[per-future profile](#per-future-profile), on branch `t3/poll-profile` with tom-split branch `poll-profile`.

## Setup

- Keyboard: tom-split, nRF52840 at 64 MHz, split over BLE. Measured on the central half; its matrix has 4 rows × 5
  columns (20 keys, col2row).
- RMK: upstream `main` at `01707a179`, plus the test commits listed below.
- Features: `nrf52840_ble`, `split`, `usb_log`, `storage`, `watchdog`, `ext_adv`, `subrating`, `adafruit_bl`, without
  `async_matrix`. `[rmk] matrix_scan_interval_us = 0`, default debouncer (`DefaultDebouncer`, 20 ms).
- No keys held during the measurements. The central was connected over USB for the log; the state of its BLE links
  during the runs wasn't recorded.
- The nRF52840 instruction cache is off unless the row says otherwise: upstream RMK doesn't enable it.

## Method

- **Rate:** complete matrix scans, counted over one-minute windows and logged as the average per second.
- **Split of each loop:** the Cortex-M cycle counter (DWT `CYCCNT`, 64 MHz) around the await at the end of each scan.
  - "Scan": from the end of one await to the start of the next, so the matrix scan and debouncing.
  - "Yield": the await itself, so the executor and everything it polls before the matrix runs again.
- `CYCCNT` stops while the CPU sleeps. In every run, scan + yield matched the period (1 / rate) within about 1%, so
  the CPU never slept and the split is exact.
- "Fewest" is the fewest cycles of a single scan in the window, a scan that no interrupt landed in.

## Results (central, plain `Matrix`)

| # | Matrix runs in | Await after each scan | Instruction cache | Scans/s | Scan | Yield | Period |
|---|---|---|---|---|---|---|---|
| 1 | main task's `join` (upstream) | `Timer::after_micros(0)` (upstream) | off | 3,013 | – | – | 332 µs |
| 2 | main task's `join` (upstream) | `Timer::after_micros(0)` (upstream) | off | 3,275 | 18.65 µs | 284.16 µs | 305 µs |
| 3 | own embassy task | `Timer::after_micros(0)` | off | 23,767 | 20.26 µs | 22.10 µs | 42 µs |
| 4 | own embassy task | `yield_now()` | off | 37,347 / 38,442 | 20.41 / 20.17 µs | 6.16 / 6.05 µs | 26 µs |
| 5 | own embassy task | `yield_now()` | **on** | 48,895 | 15.14 µs (969 cycles, fewest 911) | 5.47 µs | 20 µs |

Rows 1–2 are upstream's code with only the measurement added. Row 1 predates the cycle counter. Row 4 has two
consecutive windows.

## Facts

- With upstream's code on this BLE split central, the `Matrix` does at most about 3–4 kHz, even with
  `matrix_scan_interval_us = 0`: 3,013 and 3,275 complete scans/s (rows 1–2).
- The scan itself is not the limit: about 19 µs (rows 2–4). About 94% of each loop is the await (row 2).
- About 260 µs of that await is caused by the main task's `join`. Moving the matrix into its own task cut the await
  from 284 µs to 22 µs (rows 2–3) without changing the timer. `embassy_futures::join` polls every unfinished child each
  time the task is polled, so each wake of the main task polls all of RMK's runners.
- A zero-length `Timer` costs about 16 µs more than a plain yield (rows 3–4): the timer queue and the RTC1 time driver.
- The instruction cache made this loop about 25% faster (rows 4–5). This says nothing about current draw in normal use.

## Derived, not measured directly

- Any wake of the main task (a timer, a GPIO edge, a BLE event, a USB transfer) costs about 260 µs of CPU for polling
  the other runners, before the runner that woke does its work. The per-future profile below measured it directly,
  with a quiet matrix: at least 308 µs per wake.
- With a 1 ms scan interval, while the matrix scans continuously (without `async_matrix` always, with it while a key
  is held or debouncing), that is about 26–28% CPU (1 kHz × 260–284 µs), plus the scan and the timer.

## Per-future profile

How much each runner in the main task's `join` costs per wake, with the stock configuration: `async_matrix`, a held
key, and the matrix, BLE and USB transports in the `join` or in their own tasks.

### Setup

- Same keyboard and RMK base (`01707a179`), with `async_matrix`, `matrix_scan_interval_us` at the default 100 µs unless
  the run says otherwise, and the instruction cache off.
- USB plugged in for the log, BLE link to the peripheral up. The held key is F (`row 1, col 3`) on the central half;
  a held key on the peripheral half costs the central nothing measurable.

### Method

- **Per future:** RMK feature `poll_profile`. `run_all!` and the entry codegen wrap each runner in a future that adds
  up its polls and `CYCCNT` cycles per poll. The root wrapper logs once a minute.
- **Per task and per executor wake:** embassy-executor's `trace` hooks in tom-split (`src/exec_trace.rs`). Each task's
  polls with min, average and max cycles; and each executor wake from poll start to idle.
- **CPU busy:** `CYCCNT` over the window. It stops while the CPU sleeps, so it is busy time, interrupts included.
  Wake-up latency from sleep isn't in it, since the CPU clock doesn't run during it.
- **Outside the executor:** CPU busy minus all executor wakes. That is interrupts plus the executor's own sleep and
  wake path. The idle baseline for it is about 1.15 s per minute (radio, MPSL, USB).
- The minimum of a poll is the closest to its own cost: interrupts that land in a poll only add to it.

### Results

| Run | Configuration | Key | Matrix scans/s | CPU busy | Main-task wake |
|---|---|---|---|---|---|
| A1 | all runners in the main `join` (upstream) | none, sleep mode | – | 0.5% | 269/min; min 308 µs, avg 321 µs |
| A2 | all runners in the main `join` (upstream) | held ~47 of 60 s | ~2,600 | 79.6% (~97% while held) | 125,960/min; min 308 µs, avg 366 µs |
| B1 | matrix, BLE, USB in own tasks | none | – | – | min 117 µs, avg 128 µs |
| B2 | matrix, BLE, USB in own tasks | held ~55 of 60 s | ~6,000 (355,464/min) | 51.6% (~56% while held) | 248/min; min 117 µs, avg 139 µs |
| C | as B, `matrix_scan_interval_us = 1000` | held 60 of 60 s | 849 (50,957/min) | 9.5% | 239/min; avg 136 µs |

Main-task wake while a key is held, run A2, average cycles per poll (64 cycles = 1 µs):

| Runner | cycles | share |
|---|---|---|
| ble_transport | 9,109 | 39% |
| usb_transport | 2,860 | 12% |
| matrix | 2,648 | 11% |
| power_tracker (tom-split) | 2,321 | 10% |
| wpm_processor | 1,154 | 5% |
| super_cap (tom-split) | 1,073 | 5% |
| keyboard | 804 | 3% |
| battery_processor | 654 | 3% |
| watchdog_runner | 469 | 2% |
| storage | 176 | 1% |
| `join` and profiling overhead | ~2,170 | 9% |
| main task | 23,436 | 100% |

Own tasks, runs B and C: the matrix task's wake is 2,894–2,896 cycles on average (45 µs), min 1,358. The BLE task
wakes 4–74 times a minute at 13,400–18,000 cycles each; the USB task 90–570 times at about 5,000.

Per scan while a key is held, runs B2 and C:

| | B2 (100 µs) | C (1 ms) |
|---|---|---|
| matrix poll | 45 µs | 45 µs |
| executor, apart from the matrix poll | ~5 µs | ~7 µs |
| outside the executor, above the idle baseline | ~33 µs | ~37 µs |
| executor wakes per scan | 2.0 | 2.7 |
| scan period | ~167 µs | 1.18 ms |

### Facts

- One main-task wake costs at least 308 µs with all runners in the `join` (A1, A2), whether a key is held or not.
  Every runner costs something on every poll, even with nothing to do; `ble_transport`, itself a nested `join`,
  costs most.
- With `async_matrix` and the default 100 µs interval, a held key keeps the CPU about 97% busy and the matrix gets
  about 2,600 scans/s (A2). The matrix poll itself is 11% of each wake.
- With the matrix, BLE and USB in their own tasks, a main-task wake costs at least 117 µs, and main-task wakes no
  longer follow the matrix (B2: 248/min while held, as when idle). A held key then costs about 56% CPU at about 6,000
  scans/s (B2), and 9.5% at a 1 ms interval with 849 scans/s (C).
- About 35 µs per scan is spent outside the executor, at both intervals (B2, C).
- With the 1 ms interval a scan cycle takes 1.18 ms, not the ~1.05 ms that 33 RTC ticks plus the scan explain.
- The keyboard's sleep timeout ran out while a key was held (B2: "Entering sleep mode" 30 s after the press), so the
  matrix kept scanning in sleep mode.

### Derived, not measured directly

- Per held-key scan, the CPU does about 373 µs with the upstream `join` (A2), about 87 µs with own tasks (B2).

## Interrupts and the wake path

Where the CPU time outside the executor goes, with the configuration of run C (matrix, BLE and USB in their own
tasks, 1 ms interval). The held key is on the central half, and every window below is held and in sleep mode
throughout unless it says otherwise.

### Method

- **Interrupts:** on the first poll, tom-split copies the vector table to RAM and points every interrupt at a wrapper
  that calls the original handler between two `CYCCNT` reads. A handler's time includes any higher-priority interrupt
  that preempts it. The wrapper adds about 20–30 cycles before each handler; BLE kept working.
- **Gap:** the executor polls after every wake from `wfe`, so the cycles from the end of the idle hook to the next
  poll start are the interrupts that woke the CPU plus the sleep and wake path. Gaps are split by whether the wake
  polled a task, and gaps before task wakes are split again: end of idle hook to the first instruction of the first
  interrupt wrapper, and end of the last handler to poll start.
- **Constant latency:** `POWER.TASKS_CONSTLAT` at startup. There is no register to read back that it took effect.
- **Instruction cache:** `NVMC.ICACHECNF.CACHEEN` alternated per one-minute window in the same run (F), so both states
  are measured under the same conditions.
- Measurement overhead (trace hooks, wrappers) is about 15 µs per scan and is included in CPU busy.

### Results

Interrupts per minute, average cycles per call (64 cycles = 1 µs):

| Interrupt | D0: awake, typing, both BLE links active | D: key held, sleep mode |
|---|---|---|
| RADIO | 16,609 × 3,090 | 851 × 3,879 |
| RTC0 (MPSL) | 16,545 × 3,698 | 858 × 3,473 |
| RTC1 (time driver) | 3,410 × 910 | 57,874 × 912 |
| USBD | 408 × 1,749 | 95 × 1,753 |
| TIMER0 | never | never |

Per held-key scan, about 57,800 scans per minute:

| | D: low-power | E: constant latency | F: icache off | F: icache on |
|---|---|---|---|---|
| CPU busy | 99.5 µs | 98.5 µs | 100.7 µs | 89.8 µs |
| matrix task poll | 2,850 cycles | 2,848 | 2,896 | 2,518 |
| RTC1 interrupt | 912 | 916 | 932 | 851 |
| gap before the matrix wake | 1,989 | 1,937 | 1,979 | 1,876 |
| of which idle to first interrupt instruction | – | – | 895 | 894 |
| of which last handler to poll start | – | – | 122 | 99 |
| gap before an empty wake | 163 | 159 | 161 | 160 |

### Facts

- RADIO and RTC0 fire in pairs, one pair per BLE connection event: about 276 events/s awake with both links active
  (D0), about 14/s in sleep mode (D). One connection event costs about 106 µs of interrupt time (48 + 58 µs), so the
  link layer alone was 2.9% CPU in D0. The idle baseline follows the connection events of both links.
- RTC1 fires once per scan and costs 912 cycles (14 µs) each time, with almost no spread (D, E).
- Each scan has one more executor wake that polls no task, costing about 160 cycles: the time driver wakes the task
  with `SEV`, so the next `wfe` returns at once.
- About 895 cycles (14 µs) pass between the end of the idle hook and the first instruction of the waking interrupt
  (F). Only a few dozen cycles of code run there. Without real sleep the minimum is 171 cycles, so about 720 cycles
  (11 µs) come with each real sleep. Neither constant latency (E, about 55 cycles less per wake) nor the instruction
  cache (F, no change) removes it.
- The instruction cache cut CPU per held-key scan by 11%: the matrix poll by 13%, RTC1 by 9%, the executor by about
  13% (F).

### Derived, not measured directly

- Without measurement overhead, a held-key scan at 1 ms costs about 80 µs with the cache off: the matrix scan
  (~45 µs), RTC1 (~14 µs), sleep and wake (~14 µs) and the executor (~7 µs). About 28 µs of that is fixed per CPU wake
  and doesn't depend on code or cache, which favours a matrix that doesn't wake the CPU for each scan.
- The ~11 µs per sleep is most likely the chip's sleep entry and wake-up sequence with the CPU clock running; which
  part, and whether it draws active current, is unknown.

## Current draw

Supply current of the central with a multimeter, matrix, BLE and USB transports in their own tasks (as in run C),
USB unplugged, both BLE links connected, sleep mode. One key on the central is held by a wire between its row and
column pins. The scan interval and the instruction cache switch at runtime per 120 s window, so all windows share one
BLE state. CPU busy time is `CYCCNT` over the window; scans count complete matrix scans.

### Results

| Interval | Cache | Scans/s | CPU busy | Busy per scan | Current |
|---|---|---|---|---|---|
| 500 µs | off | 1,820 | 13.9 % | 76 µs | 1.000 mA |
| 500 µs | on | 1,820 | 12.4 % | 68 µs | 1.000 mA |
| 1 ms | off | 964 | 7.4 % | 77 µs | 0.760 mA |
| 1 ms | on | 964 | 6.7 % | 70 µs | 0.760 mA |
| 2 ms | off | 489 | 3.8 % | 78 µs | 0.449 mA |
| 2 ms | on | 489 | 3.5 % | 72 µs | 0.449 mA |
| no key, 500 µs and 1 ms | off and on | – | – | – | 0.05 mA |

### Facts

- The scan period is the interval plus 40–50 µs (549, 1038 and 2045 µs), because the timer starts after each scan.
- CPU busy time is almost all matrix wakes: about 76 µs per scan and close to zero background in sleep mode.
- The instruction cache cuts CPU busy time by about 9% and changes the current by nothing the meter shows.
- With no key pressed, the polling matrix waits for a pin interrupt, so the interval doesn't matter; 0.05 mA is the
  BLE sleep-mode baseline.
- Above that baseline the current isn't linear in the scan rate: 0.40 mA at 489 scans/s (0.82 µC per scan),
  0.71 mA at 964 (0.74 µC), 0.95 mA at 1,820 (0.52 µC).

### PPI matrix

The same setup with the PPI matrix (`t3/ppi-matrix-small`) on the central, sampling at a fixed ~1 ms, in two 30 s
windows. The peripheral kept the polling matrix. "Wakes" counts passes of the matrix loop.

| Cache | Current | CPU busy | Matrix wakes |
|---|---|---|---|
| off | 0.117 mA | 2.13 ms/s | 0 |
| on | 0.119 mA | 2.18 ms/s | 0 |

A second run stepped the PPI cycle with the runtime scan interval (16, 32 and 64 RTC2 ticks), cache off, 30 s each.
Each window starts with one forced wake (EGU1 unknown-key event) so the new cycle takes effect; it lands before the
window's counting starts.

| Cycle | Cycles/s | Current | Above no-key | CPU busy | Matrix wakes |
|---|---|---|---|---|---|
| 488 µs | 2,048 | 178 µA | 128 µA | 2.11 ms/s | 0 |
| 977 µs | 1,024 | 118 µA | 68 µA | 2.11 ms/s | 0 |
| 1.95 ms | 512 | 92 µA | 42 µA | 2.08 ms/s | 0 |

- With one held key, the PPI matrix never woke the CPU. The CPU time left is the rest of the firmware, mostly BLE
  connection events in sleep mode.
- A held key costs 0.067 mA above the no-key baseline, against 0.71 mA for the polling matrix at 1 ms and 0.40 mA at
  2 ms. With no key held, both matrices wait for a pin interrupt and draw the same.
- The instruction cache makes no difference.

### Derived, not measured directly

- At about 3–4 mA while the CPU runs, 76 µs of CPU time explains about 0.27 µC per scan, roughly a third of the
  measured charge. The rest comes with each wake but isn't counted by `CYCCNT`: clock and regulator start-up and the
  ~11 µs per real sleep. Removing wakes therefore saves more than the cycles show.
- The instruction cache should have saved about 50 µA at 500 µs if the CPU current were unchanged. It saved nothing
  measurable, so the cache's own current about cancels its saving.
- The PPI current is about linear in the cycle rate: roughly 55 nC per cycle plus about 10 µA fixed above the no-key
  baseline, against 0.5–0.8 µC per scan for the polling matrix, so a PPI sample costs 10–15× less. Per held key above
  baseline, PPI is 7× cheaper at 500 µs, 10× at 1 ms and 9.5× at 2 ms. PPI at 488 µs (178 µA) draws less than
  polling at 2 ms (449 µA).
- Part of the 55 nC per cycle is likely the drive pulse through the closed key into the input pin's pull-down (about
  2 ticks, 61 µs, per cycle), the rest the peripheral clock starting for each PPI event. Neither is measured.
- The PPI matrix's 0.067 mA is hardware, since the CPU doesn't wake. It matches the ~60 µA of the earlier PPI
  prototype; the 16 MHz clock that TIMER1–4, GPIOTE and PPI keep running is the likely cause, not measured.
- The falling charge per scan suggests a fixed cost of about 0.08 mA while a key is held, or wake costs that shrink
  when wakes come closer together. The data doesn't separate the two.

## Not measured yet

- Without the BLE stack (a USB-only keyboard). The BLE host stack, split and MPSL tasks may be what makes each poll of
  the `join` expensive; a USB-only keyboard may poll far less.
- What the ~11 µs per real sleep is, and whether it draws active current.
- Why RTC1's handler takes 900 cycles to wake one task.
- Why a 1 ms scan cycle took 1.18 ms in run C, but about 1.04 ms (962 scans/s) in a later run of the same build.
- The connection parameters of the PC link: RMK logs only the split link's, so per-link connection events can't be
  separated yet.
- The peripheral half.
- Current draw awake (not in sleep mode), and with more than one held key.
- What the PPI matrix's 0.067 mA per held key is made of.

## Reproducing

Branch `t3/matrix-scan-rate`, test commits on top of `01707a179`:

| Commit | Change | Rows |
|---|---|---|
| `4de2fd362` | Log the average complete-scan rate every minute | 1 |
| `81bc4e9af` | Log the cycles of the scan and of the await | 2 |
| `bd08e4aea` | Run the split central's matrix in its own task (macro codegen) | 3 |
| `15894775a` | `yield_now()` instead of the scan-interval timer | 4 |
| `e460667cd` | Port of the `fast-matrix` scan path for the central (not covered here) | – |
| `36a8a4f76` | Enable the instruction cache, log the fewest cycles | – |
| `497adb236` | Plain `Matrix` on the central again, cache on | 5 |

Build and flash from the tom-split worktree on branch `matrix-scan-rate`, which builds against this RMK worktree
(`scripts/rmk-dev on`): `./flash.sh -c -a`.

Per-future profile: RMK branch `t3/poll-profile` (worktree `~/.t3/worktrees/rmk/poll-profile`) on top of `01707a179`,
tom-split branch `poll-profile`:

| Commit | Change | Runs |
|---|---|---|
| RMK `bdb1d1f8b`, `2038a1d18` | `poll_profile` feature: per-future wrappers, paced logging | all |
| tom-split `f3c0c87`, `e8a5417`, `0d8543c` | enable `poll_profile`, executor trace hooks, paced logging | all |
| RMK `97f5e311f` | matrix, BLE and USB transports in their own tasks | B, C |
| tom-split `16a772c` | `matrix_scan_interval_us = 1000` | C–F |
| tom-split `f8112b5` | gaps from executor idle to the next poll start | D–F |
| tom-split `f982d01` | every interrupt timed through a RAM vector table | D–F |
| tom-split `dbe0808` | constant latency mode | E |
| tom-split `7eae115`, `9588fc2` | gap split around its interrupts, icache alternated per window, constant latency off | F |

Current draw: RMK branch `t3/power-test` (worktree `~/.t3/worktrees/rmk/power-test`) on top of `01707a179`, matrix,
BLE and USB transports in their own tasks, interval switchable at runtime; tom-split branch `power-test` (`699cad5`),
which steps the windows after USB is unplugged and types markers and results over BLE, under the name
`Tom-Split Test` with its own BLE addresses. PPI matrix: RMK branch `t3/power-test-ppi` (`t3/power-test` with
`t3/ppi-matrix-small` merged, counting matrix wakes) and tom-split branch `power-test-ppi` (`8721ed6`), central only.
