# nRF52840 PPI matrix — proof-of-concept design

## Goal

While keys are pressed, the current matrix wakes the CPU every 1 ms to scan. Each wake starts HFCLK and draws 1–2 mA on average. Prototype measurements (RTC2-based build, USB unplugged) show that a PPI-driven scan draws about 60 µA instead.

This design keeps the CPU asleep while keys are held. It wakes only to discover new keys and to report debounced transitions.

Scope: nRF52840, col2row with diodes, `async_matrix`. Other chips, `row2col`, and keyboards that already use the reserved peripherals below are out of scope.

## Debounce semantics

RMK's `DefaultDebouncer` reports a change once the new level has held for `debounce_time` ms. One sample at the old level resets it. The hardware implements this as a consecutive-sample counter with one sample per 1 ms cycle:

- A key is **present** in a cycle if its sense pin shows a rising edge while its drive pin is pulsed.
- A key is **absent** in a cycle if it shows no such edge.

## Reserved hardware

| Resource | Use |
|---|---|
| RTC2 | Scan clock. 32.768 kHz, LFCLK only. |
| TIMER1–4 | One `LowPowerCounter` per watched key (max 4 watched keys). |
| GPIOTE CH0–7 | Watched drive pins (task mode) and watched sense pins (event mode). |
| PPI CH0–16 | Wiring. CH17–31 belong to MPSL/SDC. |
| PPI groups 0–5 | One group per watched drive pin. |
| TIMER1–4 IRQs | CPU wake. |

## Scan cycle (all hardware, CPU asleep)

RTC2 runs at prescaler 0 (30.5 µs per tick). With `C` watched drive pins, each window is `W = 32 / C` ticks, so a full cycle is always about 1 ms.

- **Window start** (`RTC2.CC1 = W` → `RTC2.CLEAR`): the next drive pin goes HIGH, and its group becomes active.
- **Pulse end** (`RTC2.CC0 = 1`): every watched drive pin goes LOW. The pulse is 1 tick (30.5 µs), and the dead time is `W − 1` ticks. Expected settling time is under 1 µs.
- Drive pins that are not watched stay HIGH all the time. A new press on a sense pin that is not watched then raises that pin and fires a GPIO PORT event (existing `wait_for_high`).

### Group chain (C ≥ 2)

Group `G_k` is active during drive pin `k`'s window. It contains:

- `CC1 → SET(drive[k+1]), fork EN(G_{k+1})`
- `CC1 → DIS(G_k), fork COUNT(first key on drive[k+1])`
- `CC1 → COUNT(key)` for each further key on drive `k+1`
- `IN(sense of key) → CLEAR(key counter)` for each key on drive `k`

With `C = 1` there is no group switching. `G_0` stays enabled, and its first channel forks `SET(drive[0])` with `COUNT(first key)`.

**Hardware assumption H1.** When an event enables or disables a group, that change applies only to later events. Channels in the group that was just enabled do not fire for the event that enabled it. The `press_debounce_egu_window` (2b) and `depress_multi_one_row` (3b) prototypes observed this behaviour.

### Per-key counter

At the start of the key's window, `COUNT` runs. The rising edge on the key's sense pin, which happens while the drive pin is HIGH, then runs `CLEAR`. So the counter holds 0 after a present cycle. After `n` absent cycles it holds `n + 1` at the start of the next window.

- `CC[1] = 2`: **first absence**.
- `CC[0] = N + 1`, with `N = debounce_time` (ms): **N consecutive absent cycles**.

### PPI budget (worst case: 4 keys)

| Layout | RTC clear | Pulse end | Chain | Extra COUNT | CLEAR | Total |
|---|---|---|---|---|---|---|
| 4 drive pins × 1 key | 1 | 2 | 8 | 0 | 4 | 15 |
| 2 × 2 | 1 | 1 | 4 | 2 | 4 | 12 |
| 1 × 4 | 1 | 1 | 1 | 3 | 4 | 10 |

Everything fits within 17 channels. GPIOTE needs at most 4 drive + 4 sense = 8 channels.

## Watched keys and CPU wakes

A key is **watched** when it is either:
- **pending** (raw pressed, not yet reported), or
- **held** (reported pressed).

| Watch kind | Counter interrupts | Meaning of the wake |
|---|---|---|
| Pending | `CC[1]` first absence | Bounce. Restart, or drop if released. |
| Pending | CPU deadline `N` ms after arming | No absence for N cycles. **Report press**, switch to held. |
| Held | `CC[1]` first absence (once, then masked) | Release started, or a new key masks this sense pin. Rescan for new keys. |
| Held | `CC[0]` N absent cycles | **Report release**, stop watching. |
| — | PORT on a sense pin that isn't watched | New press. Rescan. |

Each keystroke then costs about four wakes:
1. PORT event.
2. Press confirm.
3. Release start.
4. Release confirm.

### New press on a held sense pin

Say key B is pressed on a drive pin that isn't watched, while held key A shares B's sense pin. B's drive pin is constantly HIGH, so A's sense pin stays high and A's pulse no longer produces a rising edge. A's counter reaches **first absence** within 2 cycles. The CPU then rescans, finds B, and starts watching it. B's drive pin is pulsed from then on, so A's edges come back. A is never falsely released, because its `CC[0]` needs N absent cycles.

### Wake handling

1. Stop RTC2, disable PPI channels 0–16, set the GPIOTE configs back to disabled, drive all drive pins LOW.
2. Run a software scan of raw levels, with a short settle delay between drive pins.
3. Update the watch list:
   - Each watched key keeps its TIMER slot, so a counter keeps its value across the rebuild.
   - Slots are cleared only when the key changes kind (pending → held) or restarts after a bounce.
4. Emit KeyboardEvents for the confirmed transitions.
5. If the list is empty, fall back to `wait_for_key` (all drive pins HIGH, PORT wake). Otherwise rebuild the wiring and sleep on: a TIMER IRQ, PORT on unwatched sense pins, or the earliest pending deadline.

If more than 4 keys are raw-pressed, the matrix falls back to a 1 ms software poll with the same counting semantics until 4 or fewer are left.

## Known limits

- **H1 needs measuring.** If it does not hold, the group chain cascades.
- **Edge during a pulse.** If a new press lands exactly during a 30.5 µs pulse on a held sense pin, B is detected one cycle later through first absence.
- **Rebuild gap.** Windows are not counted while the CPU is awake for a rebuild, which takes tens of µs.
- **Deadline timing.** The press deadline uses `embassy_time` (RTC1), so the press confirmation time is ±1 cycle against the hardware count.
