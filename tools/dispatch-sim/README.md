# dispatch-sim — host-side test for the solenoid dispatch path

Compiles the real [`src/power_boards.cpp`](../../src/power_boards.cpp) on your
Mac/Linux box against stub Arduino/Wire/FreeRTOS headers, swaps the PCA9685
driver for simulated chips, and drives NoteOn/NoteOff streams through
`dispatchNoteOn` / `dispatchNoteOff` with a fake clock and the same ~100 Hz
safety-tick cadence as `loop()`. No hardware, no PlatformIO.

The number that matters is **`longest_energized`**: the longest stretch a coil
stayed on without a *verified* OFF write landing. It must never exceed
`g_maxHoldMs` (2 s default). See [`docs/SAFETY.md`](../../docs/SAFETY.md).

```bash
cd firmware/tools/dispatch-sim
make check                 # every scenario; non-zero exit on any violation
SIM_VERBOSE=1 ./sim grace  # timeline of one scenario (source events + coil transitions)
```

Scenarios (`sim.cpp`): the rapid same-key pattern that used to merge notes and
defeat the hold ceiling (`rapid`, `rapid_snappy`, `rapid_failoff`), the
musical figures it must still play (`grace`, `short_repeat`, `case1_gap`), the
ceiling under repeated `fire` commands (`manual_refire`), and plain regression
checks (`rearticulate`, `long_note`, `orphan`). Add a scenario whenever you
touch the dispatch path.

The firmware-update hooks (SAFETY.md rule 9, [`docs/BLE_OTA.md`](../../docs/BLE_OTA.md) §7)
have their own three:

- `inhibit` — five coils on board 3 energized, then `set_energize_inhibit(true)`
  and 2.5 s of NoteOns, `fire`, `rawnote`, held-note re-strike ticks and sweeps
  on every board. Every attempt must be refused with **zero non-zero PWM
  writes**, and each coil must still be released by the path that owns it: the
  hold watchdog (through a glitched OFF and its retry), the re-strike lift, a
  NoteOff (straight to OFF), a deferred release, `allKeysOff()`.
- `verified_off` — strike, then `allKeysOff()` while every OFF write fails:
  `coilsVerifiedOff()` stays false until the watchdog's retry lands, and
  `lastEnergizeMs()` is the strike. Then a coil on a board that dropped
  offline: false until the health tick's verified per-chip all-off.
- `verified_off_pending` — every coil verified off, yet a deferred strike, an
  OFF still owed, or a held note between
  re-strikes keeps it false until cleared.

And the bring-up sweep (SAFETY.md rule 3):

- `sweep` — a full `sweep` over all seven boards (84 keys, 19.3 s) while OFF
  writes fail twice: across two of board 2's releases in mid-sweep, and across
  the last two releases and the sweep's closing all-offs until 300 ms after it
  returns. Each strike must stamp `lastEnergizeMs()` (it goes through
  `armOnAt()`), the first two coils must be released by the watchdog the sweep
  runs between keys once the bus is back, the last two by the loop's 10 ms
  retry, none past the hold ceiling, and `coilsVerifiedOff()` must say false
  while any of them is on. The sweep keeps its timing: one strike per key,
  150 ms on, 80 ms off.

And the power-board health tick (SAFETY.md rule 5, [`docs/SMART_PLUG.md`](../../docs/SMART_PLUG.md)):

- `health_reprobe` — board 3's chip stops answering (its 24 V rail off) while a
  coil is believed on. The 5 s check marks it offline at once, without a
  `begin()` (`g_i2cFailCount` unchanged), its coil still owed a verified OFF;
  the 1 s re-probe tries a verified all-off while it is gone and brings it
  back, verified all off, within 1.1 s of it answering again.

Playing like a pianist (2.1.7, all off by default). The strike-delay line
[`src/strike_comp.cpp`](../../src/strike_comp.cpp) is compiled in too, and `comp_tick()` runs every
simulated millisecond, after the safety ticks, as in `loop()`:

- `smooth` — `velsmooth`: `velsmooth 0` strikes exactly as 2.1.6 for every velocity in four set-ups
  (checked against the 2.1.6 formula written out in `sim.cpp`); with it on, a calibrated row's
  endpoints, a monotonic line between its points, no per-key force on a row, the flurry's half
  point, and the smooth curve plus per-key force on a key with no row.
- `comp` — `strikecomp`: a soft and a loud note sent together strike D apart and keep their
  lengths; same-key fast repeats in both orders keep off before on; `strikecomp 0`, no rows and
  `strikebypass 1` pass straight through (and bypass off defers again); a full pool sends a NoteOn
  and a NoteOff at once; a flush then `allKeysOff()` leaves every coil verified off; turning it off
  mid-flight dispatches what waits on the next pass.
- `holddrop` — `holdpwm`/`holdafter`: one rewrite to `holdpwm` at +`holdafter`; none after a
  release, with Full Power, at or below `holdpwm`, or while inhibited; a failing write tried three
  times at most (the simulator can fail non-zero writes too); the hold watchdog still cuts at the
  ceiling from the first strike; a fast repeat gets a fresh drop.

The hybrid (2.1.8, all off by default). The PCA9685 stub answers the guard's reads (channel
registers, MODE1/MODE2, prescale) and can inject a write that lands a wrong value or on the next
channel, an output switched on behind the firmware's back, a corrupted mode or prescale, and
failing reads:

- `strikewin` — one rewrite to FULL_ON at +W; none for a strike at full, after a release, with
  Full Power or while inhibited; three tries at most; `holdpwm` ignored while the window is on;
  the hold watchdog still cuts from the first strike; a fast repeat gets a fresh window;
  `strikewin 0` as 2.1.7.
- `topfull` — off is 2.1.7 for all 127 velocities; the top step (snapped), the top band (no row),
  a flurry lifted onto the top, and smooth positions within half a step of the top strike FULL_ON;
  everything below unchanged.
- `guard` — guard off sends the same writes as 2.1.7 and no reads; a garbled strike and a garbled
  OFF are corrected and counted; an OFF that never verifies stays owed until the 10 ms retry lands;
  a write landing on another channel is corrected and the stray it left is switched off within a
  scrub turn; strays on a wired and an unwired channel are switched off; a corrupted mode
  re-initialises its board on the second turn, not the first (its believed-on coil cleared only
  then); a prescale wrong once never does; failing reads change nothing.

Every scenario also asks `coilsVerifiedOff()` on every simulated millisecond
(inside the sweep too, where no safety tick runs) and fails if it ever says
"all off" while a simulated channel is on.

Limits: a perfectly regular tick, chips that always answer (an offline board is
its `connected` flag cleared; only `health_reprobe` silences one), and a fault
model that can only fail OFF writes, in up to two time windows (it also counts
every non-zero write). The original ten scenarios watch one note (C4 / board 3 /
channel 0). It exercises the state machine, not the I²C layer.
