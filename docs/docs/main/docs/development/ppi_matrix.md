# nRF52840 PPI matrix design

Implementation: `rmk/src/matrix/watched.rs` (debounce state and run loop) and `rmk/src/matrix/watched/nrf_ppi.rs`
(the nRF52840 driver). `rmk-macro` builds it for `matrix_type = "ppi"`.

## Goal

While keys are held, the polling matrix wakes the CPU every scan interval. On a BLE split central (nRF52840, USB
unplugged, sleep mode, one held key, 1 ms interval) that measured 1.48 mA, against 0.05 mA with no key held. Running
the matrix in its own task instead of the main task's `join` brought it down to 0.76 mA. The PPI matrix with the
same held key measured 0.105 mA, with no CPU wakes for the matrix.

With this matrix the CPU stays asleep while one key is held. It wakes only to find new keys and to report debounced
transitions. Two or more held keys are polled: in daily use a single key covers about 95 % of the time keys are held
(see [Daily use](#daily-use)), and it needs only RTC2, 2 GPIOTE channels and 2 PPI channels.

Scope: nRF52840, col2row with diodes, `async_matrix`, BLE through nrf-sdc. Other chips and `row2col` aren't supported.

## Debounce semantics

RMK's `DefaultDebouncer` reports a change once the new level has lasted `debounce_time` ms. A single sample at the old
level resets it. The hardware runs the same rule with one sample per cycle of `matrix_scan_interval_us`:

- The key is **present** in a cycle if its input pin rises while its output pin is pulsed.
- The key is **absent** in a cycle if there is no rising edge.

## Hardware

| Resource | Default | Use |
|---|---|---|
| RTC2 | always | Scan clock (32.768 kHz, LFCLK only) and the counter of the watched key |
| GPIOTE channels | 0 and 1 | The watched key's output pin (task mode) and input pin (event mode) |
| PPI channels | 0 and 1 | The pulse start, and the pulse end on the input edge. MPSL and SDC own CH17–31. |
| RTC2 IRQ | | CPU wake |

`rmk-macro` takes the channels in `[matrix.ppi]`. The two PPI channels are linked once, at startup, and enabled only
while a key is watched. A watch fails, and the matrix polls, when more than one key needs watching.

## Scan cycle

The cycle is `matrix_scan_interval_us` in RTC2 ticks of 30.5 µs, rounded down: 32 ticks at 1000 µs. The watched key
clocks RTC2 itself:
- `RTC2.CC0 = cycle − 1` sets the output pin HIGH: the pulse start.
- The key's input edge sets the output pin LOW and, through the fork, clears RTC2. The CLEAR lands one tick late, so
  the cycle lasts `cycle` ticks while the key is present, and the pulse only a few µs.
- While the key is absent, no edge ends the pulse, so the output pin stays HIGH and RTC2 runs on. A bounce back
  raises the input pin at once, which restarts the cycle. RTC2's count is the time since the pulse in which the key
  was last present.
- `RTC2.CC1 = cycle + 1` wakes the CPU on the first absence, for a key that reads pressed.
- `RTC2.CC2` wakes it once the key has been absent for the rest of its release debounce, for a key reported pressed.
  If the key bounced since the watch started, its debounce restarted, so the CPU reads the count and goes back to
  sleep if the debounce isn't over.

The CPU writes the compares at a count of 0, after clearing RTC2 with the last watch's STOP, and a compare written as
the count or the count + 1 may not fire (nRF52840 PS, RTC). So the cycle needs at least 4 ticks, and a
`matrix_scan_interval_us` below 123 fails the build.

Whether the key was present at all during the watch is in its GPIOTE event, which the CPU clears at the start. A read
of a running RTC can fire a COMPARE event twice (anomaly 179), which here only repeats a pulse start or a wake.

The unwatched output pins stay HIGH, so a new press on another input pin raises it and fires a GPIO PORT event. A new
press on the watched output pin raises its input pin only during the pulse, which LATCH catches. A new press on the
watched input pin keeps it HIGH, so the watched key stops seeing edges and wakes on its first absence.

## Watching keys

A key is watched while it reads pressed or is reported pressed.
- **Pending:** not yet reported. Its press deadline is `debounce_time` after first seen.
- **Held:** reported pressed.

On every wake the CPU does this:
1. Stop the hardware and give the pins back to GPIO.
2. Scan raw levels in software, with a 1 µs settle time before each output pin.
3. Debounce every key on its reading and on the time RTC2 counted.
4. If more than one key needs watching, poll every 1 ms in software instead. Every attempt would fail the same way
   until other keys go down or up, so the matrix polls without trying again until then.
5. Otherwise sleep until one of these happens:
   - an RTC2 IRQ: first absence while the key reads pressed, confirmed release while held;
   - PORT on an unwatched input pin;
   - the press deadline.

A typical keystroke costs four wakes: PORT, press deadline, release start (first absence), and release confirm.

## Measurements

A nice!nano v2 as BLE split central, connected to a host and a peripheral, USB unplugged, in sleep mode, at a 1 ms
interval. Current from a multimeter in series with the supply, CPU from the cycle counter.

| Half | No key held | 1 key held | 1 key held, polled |
|---|---|---|---|
| Central | 68 µA | 105 µA | 1.48 mA |
| Peripheral | 28 µA | 75 µA | |

That's 37–47 µA for the held key. Most of it is likely the GPIOTE input channel in event mode, which keeps a
high-frequency clock running. While the key is watched, the CPU time is the same as with no key held, about 0.3 %.
Polling takes 38 % of the CPU, about 430 µs per poll. The matrix's own scan and debounce are about 94 µs of that; the
rest is waking the main task, whose `join` polls every runner.

### Daily use

Over 31 hours of normal use, counters in a test build recorded how long each number of keys was held. The keyboard
was a split with a 10 F supercap pack in each half. The peripheral watched a single key, as this matrix does, and
polled whenever 2 or more keys were held. The central still watched 2 held keys in hardware.

| In 8 typing hours | Central | Peripheral |
|---|---|---|
| Keystrokes | 7,833 | 7,931 |
| Held time with 1 key | 93.3 % | 94.7 % |
| Held time with 2 keys | 5.5 % | 4.5 % |
| Held time with 3 or more keys, mostly a 5-key chord that printed the counters | 1.2 % | 0.7 % |

The peripheral's battery level showed 26 µA idle at night and 43 µA over 7.4 h of typing. Keys were held without
polling for 815 s of those hours; polling them would have taken about 0.3 mAh more, as much as the 7.4 h used in
all. Polling its 2-key holds cost about 0.02 mAh.

## Known limits

- **Two or more held keys are polled**, at the polling current.
- **Late detection while the key is releasing.** A new key on the watched key's input pin keeps the pin HIGH, so it
  is found at the watched key's confirmed release, up to `debounce_time` late.
- **The pulses aren't scoped.** The current is measured, but the pulses, and a new press on the watched output pin
  seen through them, haven't been traced.
- **RTC task latency.** RTC2 STOP, CLEAR and START take effect up to ~46 µs late. The matrix waits 62 µs after STOP
  before it writes RTC2 again.
