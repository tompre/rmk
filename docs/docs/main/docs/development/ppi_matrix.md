# nRF52840 PPI matrix design

Implementation: `rmk/src/matrix/watched.rs` (debounce state and run loop) and `rmk/src/matrix/watched/nrf_ppi.rs`
(the nRF52840 driver). `rmk-macro` builds it for `matrix_type = "ppi"`.

## Goal

While keys are held, the polling matrix wakes the CPU every scan interval. On a BLE split central (nRF52840, USB
unplugged, sleep mode, one held key, 1 ms interval) that measured 1.48 mA, against 0.05 mA with no key held. Running
the matrix in its own task instead of the main task's `join` brought it down to 0.76 mA. The PPI matrix with the
same held key measured 0.12 mA, with no CPU wakes for the matrix.

With this matrix the CPU stays asleep while keys are held. It wakes only to find new keys and to report debounced
transitions.

Scope: nRF52840, col2row with diodes, `async_matrix`, BLE through nrf-sdc. Other chips and `row2col` aren't supported.

## Debounce semantics

RMK's `DefaultDebouncer` reports a change once the new level has lasted `debounce_time` ms. A single sample at the old level resets it. The hardware runs the same rule with one sample per cycle of `matrix_scan_interval_us`:

- A key is **present** in a cycle if its input pin rises while its output pin is pulsed.
- A key is **absent** in a cycle if there is no rising edge.

## Reserved hardware

| Resource | Use |
|---|---|
| RTC2 | Scan clock (32.768 kHz, LFCLK only) |
| TIMER1–4 | One `LowPowerCounter` per watched key, so at most 4 watched keys. Free TIMERs are shut down with SHUTDOWN: a started TIMER draws current even when nothing counts, and STOP alone doesn't end that (anomaly 78). |
| EGU1 | Event for the group chain, and the "unknown key" wake |
| GPIOTE CH0–7 | Watched output pins (task mode), then watched input pins (event mode) |
| PPI CH0–16, groups 0–3 | Wiring. MPSL and SDC own CH17–31. |
| TIMER1–4 and EGU1_SWI1 IRQs | CPU wake |

## Scan cycle (hardware only)

The cycle is `matrix_scan_interval_us` in RTC2 ticks of 30.5 µs, rounded down: 32 ticks at 1000 µs. With `C` watched output pins, each one gets a window. Windows 1 to C − 1 last 3 RTC2 ticks each; window 0 takes the rest of the cycle. Each window ends with a one-tick pulse, so all pulses fall at the end of the cycle, and after a rewire every key is first sampled about one cycle after the CPU's scan.

- **Window end.** A PPI-triggered RTC CLEAR lands one tick late, so a window that ends at compare `n` lasts `n + 1` ticks.
  - Window 0 ends at `RTC2.CC3 = cycle − 3(C − 1) − 1`. Its link is in group 0. It lasts at least 4 ticks: the CPU writes `CC2` and `CC3` at a count of 0, after clearing RTC2 with the last watch's STOP, and a compare written as the count or the count + 1 may not fire (nRF52840 PS, RTC).
  - Windows 1 to C − 1 end at `RTC2.CC1 = 2`. They share one link, which is in each of their groups.
  - Both links trigger `EGU1.TRIGGER0` and `RTC2.CLEAR`.
- **Pulse start.** One tick before the window ends, the active group sets its output pin HIGH: on `RTC2.CC2 = CC3 − 1` in window 0, on `RTC2.CC0 = 1` in the others.
- **Pulse end and next window.** On `EGU1.TRIGGERED0`, the active group pulls its output pin LOW, fires `COUNT` on each counter for a key on that output pin, enables the next group and disables itself. The chain runs on an EGU event, as it did in prototype 2b, rather than directly on the RTC compare. When one group is enabled and another disabled at the same time, the enable wins for a channel in both groups (nRF52840 PS, PPI), so the shared short-window link stays enabled from window 1 to window C − 1.
- **Sense edge in window `k`.** The group has one channel per watched input pin `r`:
  - If a watched key sits at (k, r) and read pressed at the last scan, the channel clears that key's counter.
  - Otherwise it triggers `EGU1.TRIGGER1` to wake the CPU. Either an unwatched key was pressed, or a releasing key bounced. Without this channel, a third key inside the rectangle of two held keys would never be seen.
- **Unwatched output pins** stay HIGH. A new press on an unwatched input pin fires a GPIO PORT event, and LATCH catches even the short pulses. A new press on a watched input pin keeps that pin HIGH. The keys on that pin then stop seeing edges and wake on first absence.

**Hardware assumption H1.** Channels in a group don't fire for the event that enables the group. Prototype 2b observed this. If it fails, the chain cascades through every group within one tick.

### Counter values

At pulse end, `COUNT` runs after any edge in the same window has already done `CLEAR`. So the counter is:
- 1 after a present cycle.
- `n + 1` after `n` consecutive absent cycles.

Software resets a counter to 1 with CLEAR followed by COUNT.

- `CC[1] = 2`: **first absence**.
- `CC[0] = N + 1`, with `N` the cycles in `debounce_time`, rounded up: **release confirmed**.

### PPI budget

The channel count is window ends (1 if C = 1, else 2) + pulse starts (C) + Σ⌈(keys on drive + 1)/2⌉ + chain (0 if C = 1, else C) + C × (watched input pins).

| Layout | Channels |
|---|---|
| 1 drive × 4 keys | 9 |
| 2 keys, diagonal | 12 |
| 2 × 2 full | 14 |
| 2 + 2 keys on 4 input pins | 18, so software fallback |
| 4 drives on 1 input pin | 18, so software fallback |
| 3 keys, all distinct | 20, so software fallback |

### Cycle length

Window 0 needs at least 4 ticks and every further window 3, so the cycle limits the watched output pins:

| `matrix_scan_interval_us` | Ticks | Watched output pins |
|---|---|---|
| 123 | 4 | 1 |
| 214 | 7 | 2 |
| 306 | 10 | 3 |
| 397 | 13 | 4 |

A shorter interval than 123 µs fails the build. Keys on more output pins than fit are polled.

## Watching keys

A key is watched while it reads pressed or is reported pressed.
- **Pending:** not yet reported. Its press deadline is `debounce_time` after first seen.
- **Held:** reported pressed.

On every wake the CPU does this:
1. Stop the hardware and give the pins back to GPIO. Counters keep their values.
2. Scan raw levels in software, with a 1 µs settle time before each output pin.
3. Act on each watched key:

| State | Condition | Action |
|---|---|---|
| Held | `CC[0]` event | Report release, stop watching |
| Held | Reads pressed | Reset counter (a present sample) |
| Pending | Reads released | Stop watching. A new press restarts debounce |
| Pending | Reads pressed | Reset counter. On a `CC[1]` event, restart the deadline unless a key on an unwatched (HIGH) output pin explains the missing edge |
| Pending | Reads pressed, deadline passed | Report press, switch to held |

4. Start watching any newly down keys.
5. If more than 4 keys are down, they use more output pins than fit in the cycle, or the wiring needs more than 17 channels, poll every 1 ms in software instead. Every attempt would fail the same way until other keys go down or up, so the matrix polls without trying to rewire until then.
6. Otherwise rewire and sleep until one of these happens:
   - a counter IRQ: `CC[1]` while the key reads pressed, `CC[0]` while held;
   - the EGU unknown-key wake;
   - PORT on an unwatched input pin;
   - the earliest press deadline.

A typical keystroke costs four wakes: PORT, press deadline, release start (first absence), and release confirm.

## Measurements

A nice!nano v2 as BLE split central, connected to a host and a peripheral, USB unplugged, in sleep mode, at a 1 ms
interval. Current from a multimeter in series with the supply, CPU from the cycle counter.

| Held keys | Watched output pins | Current | Matrix wakes |
|---|---|---|---|
| None | 0 | 58 µA | 0 |
| 1 | 1 | 120 µA | 0 |
| 2 on one output pin | 1 | 130 µA | 0 |
| 4 on one output pin | 1 | 144 µA | 0 |
| 2 on different pins | 2 | 166 µA | 0 |
| 2 × 2, with diodes | 2 | 175 µA | 0 |
| 3 on 2 input pins, with diodes | 3 | 195 µA | 0 |
| 3 on different pins (polls) | 0 | ~2 mA | ~890/s |

While keys are watched, the CPU time is the same as with no key held, about 0.3 %. Polling takes 38 % of the CPU,
about 430 µs per poll. The matrix's own scan and debounce are about 94 µs of that; the rest is waking the main task,
whose `join` polls every runner.

## Known limits

- **H1 isn't scoped directly.** Chains of 2 and 3 watched output pins ran on hardware without wakes, but the output pins haven't been scoped.
- **Some layouts use polling.** Three keys on distinct drive and input pins, four keys on three or more drive pins, and 2 + 2 keys on four input pins exceed the PPI budget, so the matrix falls back to software polling.
- **Late detection while a key is releasing.** A new key that masks a releasing held key is found at its first edge if that edge lands in the held key's window. Otherwise it is found at the confirmed release, up to `debounce_time` late.
- **RTC task latency.** RTC2 STOP, CLEAR and START take effect up to ~46 µs late. The matrix waits until 62 µs after STOP before it restarts.
- **Minimum debounce time.** `debounce_time` must span at least 2 cycles.
