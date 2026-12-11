# Matrix scan-rate measurements

Measurements of how fast RMK's plain `Matrix` scans, and where the CPU time goes, on a real keyboard. Taken in
December 2026 on branch `t3/matrix-scan-rate` (RMK) with tom-split branch `matrix-scan-rate`.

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
  the other runners, before the runner that woke does its work. This assumes the other runners cost about the same
  when the matrix isn't spinning; it wasn't measured with a quiet matrix.
- With a 1 ms scan interval, while the matrix scans continuously (without `async_matrix` always, with it while a key
  is held or debouncing), that is about 26–28% CPU (1 kHz × 260–284 µs), plus the scan and the timer.

## Not measured yet

- Without the BLE stack (a USB-only keyboard). The BLE host stack, split and MPSL tasks may be what makes each poll of
  the `join` expensive; a USB-only keyboard may poll far less.
- Which runners make up the ~260 µs.
- The peripheral half.
- Current draw: the CPU share above should show up as current, but no current was measured. Same for the instruction
  cache, which may have drawbacks that only a current measurement shows.
- A nonzero `matrix_scan_interval_us`, and `async_matrix`.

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
