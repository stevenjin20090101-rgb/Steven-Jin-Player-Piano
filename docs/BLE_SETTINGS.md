# Bluetooth settings channel — spec for the firmware

> **Implemented in firmware 2.0.0 (2026-10-01)**, with corrections found while building it
> against the linked sources. They are made in place below:
> §1 the NUS service is created *before* `MIDI.begin()`; §2 four lines per loop pass in the
> console's own buffer; §3 replies are mirrored only to the Bluetooth client that asked, sent
> with the checked low-level notify; §4 `!fw` is the version string and `get` takes names with
> or without `!`; §5 the allow-list is default-deny and refusals use fixed words; §8 is fixed.
> Code: `src/ble_console.cpp`, `src/console_out.cpp`, `handleLine()` in `src/main.cpp`.

**Purpose.** Let the "Steven Piano" Android app (`Player Piano/android/`) read and adjust
the piano's lighting, feel, and pedal settings over Bluetooth, using the *existing* serial
console commands. Today those commands are reachable only over USB serial and the Web
Serial GUI. This document is the contract between the firmware and the app; the app side
is being built against it now (`android/BUILD_SPEC.md › Piano settings over Bluetooth`).

Written by the app-side session on 2026-09-24 from a full read of `src/main.cpp`
(`handleLine`, lines ~705–1195), `src/settings.cpp`, `gui/piano-control.html`, and the
NimBLE 1.4.3 / BLE-MIDI 2.2 sources actually linked. Nothing here changes what any
command does; it only adds a second way in and a machine-readable way out.

## 1. Transport: Nordic UART Service next to BLE-MIDI

Add the standard Nordic UART Service (NUS) to the same NimBLE server that BLE-MIDI uses.

| Item | Value |
|---|---|
| Service | `6E400001-B5A3-F393-E0A9-E50E24DCCA9E` |
| RX characteristic (app → piano) | `6E400002-B5A3-F393-E0A9-E50E24DCCA9E`, properties WRITE + WRITE_NR |
| TX characteristic (piano → app) | `6E400003-B5A3-F393-E0A9-E50E24DCCA9E`, property NOTIFY (CCCD 0x2902) |
| Security | none, same as BLE-MIDI (no bonding, no encryption) |
| Advertising | **unchanged.** The MIDI UUID + flags + appearance already fill 25 of 31 bytes; the app finds NUS by service discovery after connecting on the MIDI UUID |

Implementation notes (NimBLE 1.4.3, the version that is linked):

- **Create the NUS service before `MIDI.begin()`, not after** (corrected 2026-10-01; this
  note used to say "right after"). `MIDI.begin()` ends with `advertising->start()`, which
  runs the single GATT server start (`NimBLEAdvertising.cpp:428`). A service created after
  that runs `serviceChanged()` → `resetGATT()`, which calls `start()` on every service —
  including the new one, which has no characteristics yet — and the real `start()` later
  reuses that empty definition, so the service ends up registered twice, the first time
  empty. `setup()` therefore does: `NimBLEDevice::init(name); NimBLEDevice::setMTU(255);
  srv = NimBLEDevice::createServer();` → create and `start()` NUS on `srv` → then
  `MIDI.begin()` (its `init()` is then a no-op, `createServer()` returns the same server,
  and its `advertising->start()` runs the one GATT start). After that, the firmware checks
  that RX and TX have real attribute handles and logs one `[ble]` line. MIDI's own handles
  move once with 2.0.0; clients rediscover on each connection.
- Keep the library's `MyServerCallbacks` as the server callback (there is one slot; the
  firmware's connect/disconnect handling depends on it): never call `srv->setCallbacks()`.
  Use *characteristic* callbacks for NUS RX and for the TX CCCD subscribe.
- The connect/disconnect stop logic stays exactly as it is: any disconnect still runs the
  full all-off. NUS shares the single connection with MIDI; the app opens one link.

## 2. Threading: never parse on the Bluetooth task

`onWrite` for NUS RX runs on the NimBLE host task (core 0). It must **only append the
received bytes to a FreeRTOS byte queue** (≥ 512 bytes; drop with a counter when full,
never block). As built: a 1 KB stream buffer; each write goes in whole or not at all, as
one frame tagged with the connection that wrote it. The main `loop()` drains that queue
into the console's **own** 80-byte line buffer (never the serial reader's `s_lineBuf`;
end on `\n` or `\r`, blank lines skipped, 79 characters kept of a longer line as on USB)
and calls `handleLine(line, SRC_BLE)` on core 1, as serial input does, **at most 4 lines
per pass**; a line whose command is `testmin`, `testmax` or `panic` (they block for
150–200 ms) ends that pass. Solenoid dispatch, I²C, LEDs and the safety watchdogs stay on
the loop. Bluetooth lines count as activity for the screen's idle dimmer, like serial
lines.

## 3. Output: a tee that mirrors console replies to NUS TX

`handleLine()` and the functions it calls print replies straight to `Serial`. Add a
`Print` subclass (a tee) whose `write()` goes to `Serial` **and** into a TX ring buffer
(8 KB; `help` is ~5.2 KB). Route every reply that a command produces through it: the
`  …` reply lines in `handleLine`, `help`, `status`, the `[settings]` and `[pedal]` lines
printed by the functions it calls, and the `> line` echo (the app ignores lines starting
with `> `). Heartbeats, boot banners and debug chatter stay on serial only.

**Replies go to the asker** (corrected 2026-10-01). The tee copies into the ring only the
output produced while a line that arrived over NUS is being handled, and only when the
connection that wrote it is subscribed to TX (a mirror flag around that `handleLine` call).
USB commands are never mirrored — the web GUI's MIDI player streams `note` lines, and the
app would take someone else's `dump` for its own. NUS commands still print to Serial as
well. With no subscriber nothing is queued. The ring holds one asker's reply at a time.
As built, `[vol]` (from `set_master_volume()`) and `[test]` (from the sweep, refused over
NUS anyway) stay Serial-only: they come from `power_boards.cpp`, which the dispatch
simulator compiles without the tee. The app re-reads `fullpower` after a `volume` write.
When a reply does not fit in the ring, it is cut at a line boundary (counted in `status`).

The loop flushes the TX ring once per pass, near the end of `loop()`, as notifications to
the asking connection: chunks of at most `MTU − 3` bytes, at most 8 notifications per loop
pass, in order, lines ending in `\n` (a chunk may split a line; the app reassembles). It
uses the **checked low-level send** (corrected 2026-10-01): `ble_hs_mbuf_from_flat()`
then `ble_gattc_notify_custom()`, never `NimBLECharacteristic::notify()`, which in 1.4.3
neither checks the mbuf nor the return code. It stops for the pass while fewer than 5
mbufs are free (the stack's own ATT responses come from the same 12-block pool); any
failure keeps the bytes for the next pass. When the asker disconnects, unsubscribes or
comes back as a new subscription, the ring is discarded.

## 4. Two new commands: `dump` and `get`

Every reply today is free text written for people. The app needs one parseable form.

**`dump`** prints one line per tunable, `name=value`, then a final line `end`. The
`name` is the **command name that sets it**, so the app can write back with
`name value`. Values: integers as decimal; floats with two decimals; booleans `0`/`1`.
Read-only facts are prefixed `!`. Exact list and order:

```
!proto=1
!fw=<the version string, e.g. 2.0.0+a1b2c3d (BLE_OTA.md section 2)>
!ota=<none|pending|confirmed>      (the running image's update state, see BLE_OTA.md section 9: none = flashed over USB, pending = not yet confirmed, confirmed = self-test passed)
!ble=1
!boards=OK,OK,MISSING,OK,OK,OK,OK          (7 entries, MIDI 24-35 first)
!i2cfails=<n>
!pedalboard=absent|online
!uptime=<seconds>
!repeatms=<ms>                     (the shortest steady same-key repeat period the piano honours now, see below)
!temp=<°C, one decimal>             (diagnostics, docs/BLE_DIAG.md, from 2.0.1: the die temperature, read when asked; empty if the sensor gives nothing)
!heap=<bytes>                       (free heap now)
!heapmin=<bytes>                    (lowest free heap since boot)
!heapblock=<bytes>                  (largest free block)
!heapsize=<bytes>                   (the heap's whole size)
!reset=poweron|software|panic|watchdog|brownout|usb|other
!crashes=<n>                        (crash resets in a row, as counted at this boot; cleared after 30 s of healthy uptime)
!tasks=<n>                          (FreeRTOS tasks)
!stack=<bytes>                      (the loop task's stack never used)
!taskstack=loop:<bytes>,lvgl:<bytes>
!looprate=<passes per second>       (over the last whole 5 s; 0 until the first window has passed)
!loopms=<ms, one decimal>           (the longest loop pass in that window)
!rssi=<dBm>                         (the link's signal as the piano hears it; empty with no central connected)
!active=<n>                         (solenoid channels believed energized now)
!trips=<n>                          (hold-watchdog releases since boot)
!lockproto=1                        (the Bluetooth lock is present, docs/BLE_LOCK.md, from 2.1.0)
!lock=open|claimed|pairing
!auth=0|1                           (the connection that asked has proved a key; 1 on an open piano and over USB)
!nonce=<32 hex>                     (the asking connection's 16-byte nonce; 32 zeros over USB)
!guest=<seconds left>               (guest play; 0 = off)
!restartproto=1                     (the `restart` command exists, §5, from 2.1.1)
!ledcolorproto=1                    (ledcolor, ledtint, ledfade and ledambient exist, from 2.1.2)
!ledrestproto=1                     (ledrest exists, from 2.1.3)
!stepsproto=1                       (velsteps, steptable and calstrike exist, from 2.1.5)
!stepkeys=0..128                    (keys holding a calibration row)
!boardaddrproto=1                   (boardaddr exists, from 2.1.6)
!strays=<hex,hex,…>                 (addresses answering on the power bus that are no board, pedal or All Call; empty with none)
!compproto=1                        (velsmooth, strikecomp, stepdelay, strikebypass, holdpwm and holdafter exist, from 2.1.7)
!strikelag=<ms>                     (the strike-delay lag in force now; 0 when compensation is not in force)
!delaykeys=0..128                   (keys holding a strike-delay row)
!calat=<ms>                         (the controller's millis() at the last calstrike that landed; 0 before any; from 2.1.7)
!hybridproto=1                      (strikewin, topfull and i2cguard exist, from 2.1.8)
!i2cfix=<n>                         (coil writes the board guard read back wrong and wrote again, since boot)
!strayfix=<n>                       (outputs the guard's scrub found on behind the firmware's back and switched off, since boot)
!chipfix=<n>                        (boards the scrub re-initialised for a wrong mode or prescale, since boot)
leds=0|1
ledmode=0..3
ledbright=0..255
ledcount=1..300
ledoffset=-300..300
ledscale=10..400
ledtail=0..255
ledreverse=0|1
reactcolor=0..7
ledglow=0..10
velbright=0|1
decay=1..40
rainspeed=1..40
ledcolor=<6 lowercase hex digits, RRGGBB>
ledtint=off|<6 lowercase hex digits>
ledfade=0..5000
ledambient=0..64
ledrest=0|1
dimsecs=0..3600
dimfloor=0..255
keyviz=0|1
fullpower=0|1
volume=0..100
velcurve=0.40..3.00
velsteps=0|2..8
velsmooth=0|1
strikecomp=0|1
holdpwm=0|200..4095
holdafter=20..500
strikebypass=0|1
strikewin=0|40..300
topfull=0|1
i2cguard=0|1
velmult=0.10..5.00
min=0..4095
minblack=0..4095
max=0..4095
humanvel=0..30
humantime=0..40
burstgap=0..600
burstboost=0..100
minstrike=0..500
isostrike=0..500
isogap=0..2000
gap=0..300
hold=50..4000
restrike=0|40..1000
freq=24..1526
keyforce_white=<mean multiplier of the white keys, 2 decimals>
keyforce_black=<mean multiplier of the black keys, 2 decimals>
pedalon=0|1
pedalhalf=0|1
pedalup=80..600
pedaldown=80..600
boardaddr=<7 lowercase hex addresses in board order, e.g. 40,41,42,43,44,4d,46>
end
```

`minwhite` is the same variable as `min`; dump reports it once, as `min`.

`!repeatms` (added 2026-10-01, a compatible addition: the app keeps facts it does not know
and ignores them) is the shortest steady same-key repeat period the dispatch layer honours
with the current settings, `minstrike + gap + 2 × 10 ms` (each deferred release and deferred
strike runs on the 10 ms safety tick); it changes when `minstrike` or `gap` does. The first
repeat after a lone note can additionally wait up to `isostrike − minstrike`.

The diagnostics facts from `!temp` to `!trips` (added 2026-10-08 for 2.0.1, docs/BLE_DIAG.md) are compatible
additions of the same kind: read-only, computed when asked, listed after `!repeatms`. Two values can be empty
(`!temp` when the sensor gives nothing, `!rssi` with no central connected); a client shows an empty row.

The lock facts from `!lockproto` to `!guest` (added 2026-10-12 for 2.1.0, docs/BLE_LOCK.md) follow `!trips`.
`!auth` and `!nonce` belong to the connection that asked: the Bluetooth console tells the lock which
connection it is serving while it runs the line. The nonce is made on that connection's first ask and renewed
after every `auth` attempt; over USB `!auth=1` and the nonce reads 32 zeros. All five are readable by an
untrusted connection (`dump` and `get` stay open on a claimed piano), and change at once. From 2.1.0 the
console also hands `claim`, `auth` and `lock …` to the lock before the allow-list of §5, and on a claimed
piano an untrusted connection may run only `dump`, `get`, `status`, `help`, `off` and `broadcast`
(`  refused — not authorised (send auth first)` for anything else).

`!restartproto=1` (added 2026-10-21 for 2.1.1: the `restart` command exists) follows `!guest`, a compatible
addition of the same kind; the app sends `restart` only to a piano that lists it.

**The strip's colour** (added 2026-11-07 for 2.1.2, the app's M80; `!ledcolorproto=1` follows
`!restartproto`). Four tunables, listed after `rainspeed`, set the one colour that Static mode and the Solid
palette (`reactcolor=1`) show. They are written like every other setting, `name value`:

- `ledcolor RRGGBB` — the strip's own colour, exactly six hex digits in any case (no `#`, no `0x`), read back
  in lowercase. Saved (NVS `ledColor`, the value the controller's colour wheel sets too).
- `ledtint RRGGBB` / `ledtint off` — a live colour shown over `ledcolor` until `ledtint off`, another
  `ledtint`, or a restart. **Never saved**: `save` and the 30 s auto-save do not know it, so it costs no
  flash wear however often it is sent (the app sends the album art's colour at each piece and on connect).
  Changing `ledmode` or `reactcolor` keeps it.
- `ledfade 0..5000` — milliseconds the strip cross-fades (eased in and out) whenever the colour shown changes,
  from either key; a change in the middle of a fade starts from the colour on the strip at that moment, so
  nothing jumps. 0 is a cut. Default 1500. Saved. A colour picked on the controller's own colour wheel shows
  at once, so the strip keeps up with the finger; the screen's preset swatches fade like a written value.
- `ledambient 0..64` — Reactive with the Solid palette only: the whole keyed strip glows in the colour shown
  at this level (of 255, before `ledbright`; the cap keeps the glow's draw small on its 5 A supply), and the
  notes ride on top of it: a note's level runs from the glow up to full, and as it fades its colour eases
  from the colour it was struck in into the glow. 0 (the default) is the look before 2.1.2, exactly. Saved.
  In other modes and palettes it is kept and does nothing.

The colour shown is `ledtint` while it is set, else `ledcolor`. In the Solid palette a note takes the colour
shown at the moment it is struck (mid-fade, the colour between) and keeps it as it fades. Rainbow and the other
palettes do not use these four. Cost: a still strip pushes no frames (Static once per change, a still glow
once); a fade pushes frames at the normal ~30 fps until it lands, no more than Reactive does while notes play.
Nothing in the solenoid path changes.

Refusals (§5's wording): `  usage: ledcolor RRGGBB (6 hex digits)`, `  usage: ledtint RRGGBB|off`,
`  ledfade out of range (0..5000 ms)`, `  ledambient out of range (0..64)`.

**At rest between pieces** (added 2026-11-08 for 2.1.3, the app's M81; `!ledrestproto=1` follows
`!ledcolorproto`). One live key, listed after `ledambient`:

- `ledrest 0|1` — Reactive mode (`ledmode=3`) only: 1 shows the whole keyed strip solid in the colour shown
  (`ledtint` while set, else `ledcolor`) at full level (255 before `ledbright`) — Static's look, inside
  Reactive; 0 is Reactive as before 2.1.3. The app sends 1 when a piece ends and 0 as the next one starts.
  **Never saved**, like `ledtint`: `save` and the 30 s auto-save do not know it, and it is 0 at boot. Set over
  Bluetooth it **ends with the link that set it**: when that connection drops (the tablet gone, or letting go
  for guest play), it goes back to 0 with the fade, so another device's notes show as before. Set over USB it
  lasts until a restart or `ledrest 0`. The last writer owns it. Rainbow, Static and Off keep it and ignore it.

The change either way fades over `ledfade`, eased, from what the strip shows at that moment: from solid down to
the glow (`ledambient`, Solid palette) or to dark, and back up; a change in the middle of a fade starts from where
it is, and `ledfade 0` is a cut. A colour change at rest (a new `ledtint`) cross-fades as above. A mode switch
into Reactive shows the rest state at once, as every mode switch does. Notes during the fade ride on top of the
layer as they do on the glow, a note's level from the layer's up to full, never above; with the other palettes
the palette's notes draw over the rest colour as it fades out. Cost: at rest the strip draws what Static draws
(the keyed LEDs at `ledbright`), never more; a still rest layer pushes one frame when its fade lands, and a fade
pushes frames at the normal ~30 fps until it lands. Nothing in the solenoid path, the watchdogs or the safety
layers changes. Refusal: `  usage: ledrest 0|1`.

**Soft release removed** (2026-11-18, 2.1.4). The release cushion — a weak current held about 22 ms after a
NoteOff to brake the plunger — crashed the keys in play, so it is gone: every key-up is a plain cut to 0 through
the verified-OFF path, and no preset turns anything back on. `softrelease`, `releasepwm` and `releasems` are no
longer in `dump` (`get` answers `  unknown setting`); writing any of them, over USB or Bluetooth, answers
`  unknown — soft release was removed in 2.1.4 (every key-up is a plain cut)`, which the app reads as a refusal.
The three stay on the Bluetooth allow-list only so that reply, not the USB-only refusal, comes back. Their old
NVS values are left in place and never read.

**A board at another address** (2026-11-20, 2.1.6; `!boardaddrproto=1` and `!strays` follow `!stepkeys`;
`boardaddr` is the last row of `dump`). The new piano's C6 board (board 5, MIDI 84–95) answers at 0x4D: its A3
switch never closes. Steven chose a setting on that piano over a solder bridge or a new switch, and "only locked to
this piano".

- `boardaddr <board 0..6> <hex>` (with or without `0x`, any case) or `boardaddr <board> default` (0x40 + board).
  Device-specific: it lives only in this controller's NVS (`boardAddr`), a release never carries one, an update
  keeps it, and a factory `reset` writes it back like the lock's keys (it describes this piano's hardware); only
  `default` removes it. Saved at once. Trusted-only on a claimed piano.
- Refused unless every coil is verified off with nothing queued (`coilsVerifiedOff()`), during an update or a wave
  test, and for an address a board may not take. Replies: `  boardaddr 5 = 0x4D: OK (it answers)` or
  `: MISSING (nothing answers there)` (the address takes either way); refusals
  `  usage: boardaddr [<board 0..6> <hex 40..77>|default]`,
  `  boardaddr refused: a coil is on or a note is queued: stop playing first`, `  boardaddr refused: updating firmware`,
  `  boardaddr refused: the bus is busy (an update or a wave test)`, and for the address itself
  `  boardaddr refused: ` followed by one of `a power board answers at 0x40..0x77 only`,
  `0x78..0x7F are reserved on the I2C bus`, `0x70 is All Call (every board answers it)`,
  `0x71, 0x72 and 0x74 are the boards' group addresses`, `that is the pedal board's address`,
  `board <j> already answers at 0x<NN>`. A board's own default has no special pass.
- `boardaddr` alone prints one line per board (`  boardaddr 5 = 0x4D (set on this piano; default 0x45) (MIDI 84-95):
  OK`); `status`'s board lines end ` (set on this piano)` for a moved board.
- At boot a saved address is applied before the board is first begun; one that would now clash is dropped (logged).
  Board indices, `!boards`, the hold watchdog, the health re-probe and the verified OFF all work by board index and
  follow the move; All Call still reaches every board.
- `!strays`: the boot scan, re-probed whenever it is asked while every coil is verified off and no update or wave
  test runs (otherwise the last list). A probe is an address byte and a stop; nothing is written. The app offers
  "use it as C6 on this piano" when a board is MISSING and exactly one stray answers.

**Measuring strike delays without a cable** (2.1.7, `!calat`). After a `calstrike` lands, `get calat` answers the
controller's own `millis()` at that strike. A listener (the tablet's microphone) that hears two strikes takes the time
between them from this clock, exact to the millisecond, rather than from when Bluetooth delivered the replies (a
connection interval of jitter each). The difference in strike delay between two strikes is then
(heard B − heard A) − (calat B − calat A), with no clock to synchronise: strike a reference (a key's loudest step) next
to each soft step, and the same across keys. The two clocks drift apart by a few ms a minute, so compare strikes a few
seconds apart, not minutes. Those differences, shifted so the smallest is 0, are the `stepdelay` rows.

**Distinct loudness steps** (2026-11-18, 2.1.5; `!stepsproto=1` and `!stepkeys` follow `!ledrestproto`). Steven:
"distinct notes of soft and hard", and the usable force window is tiny, so as many clearly different steps as it
holds. With `fullpower=0` and `velsteps` N (2..8), every NoteOn snaps to one of N fixed strike forces:

- The band: velocity × `velmult` × `volume`/100, cut into N equal bands. No random scatter (`humanvel` is ignored),
  and the volume only moves a note to a lower band, never below the lowest step. A note inside a tight flurry
  (under half `burstgap` since the last strike, with `burstboost` above 0) goes up one step, never more.
- A key with a calibration row strikes at its own measured PWMs: the N bands are mapped onto its row, rounding to
  the nearest; per-key force (`keyforce`) is not applied on top. Any other key spreads the N steps over its
  `min` (or `minblack`)..`max` with `velcurve`, then its per-key force, as before.
- `velsteps 0` is the smooth curve exactly as before 2.1.5. Full Power on overrides both. **Stock**: `fullpower 0`,
  `velsteps 5`; a piano with a saved `fullpower` keeps it until a person or the calibration writes `fullpower 0`.
  `panic` still forces Full Power on.

Commands (all trusted-only on a claimed piano):

- `velsteps 0|2..8` — saved. Refusal: `  velsteps out of range (0 or 2..8)`.
- `steptable <note> <p1> … <pN>` — that key's row: 2..8 PWMs, each 1..4095, strictly rising (4095 is full on).
  `steptable <note>` prints it (`  steptable 60: 1200 1700 2600`, or `  steptable 60: not calibrated`);
  `steptable <note> clear` forgets it; `steptable clear` forgets every row. Saved by `save` or the 30 s auto-save
  (NVS blob `stepTbl`). Refusal: `  usage: steptable <note> [p1..pN rising 1..4095 | clear] | steptable clear`.
- `calstrike <note> <pwm>` — the listening calibration's strike: that key at a raw PWM (1..4096; 4095 and up are
  full on) for 100 ms, then the verified OFF, bypassing velocity, steps, per-key force and volume. One every 300 ms
  across all keys, so a key in calibration is energized at most a third of the time. The hold watchdog, the update
  lock-out and the verified-OFF retry apply as to any strike. Replies: `  calstrike 60 at 2400: struck for 100 ms`;
  refusals `  usage: calstrike <note 0..127> <pwm 1..4096>`, `  calstrike refused: too soon (one every 300 ms)`,
  `  calstrike refused: that key is busy or has no board` (energized, or a queued strike, release or held note:
  a calibration never cancels a song's pending release). Refused while a firmware update runs.

Replies the calibration also relies on (unchanged from earlier firmware): `fullpower 0` answers
`  fullpower = OFF — velocity-mapped PWM with min/max/velmult.` (in step mode that PWM is the step's), and
`fullpower 1` answers `  fullpower = ON — every NoteOn drives FULL_ON. Max force, no hum, no velocity.` (any
value other than 0 is on). `save` answers `[settings] saved to NVS`, or `[settings] save FAILED …` when NVS
cannot be opened (not a refusal word: check for `saved`). `velsteps 5` answers
`  velsteps = 5: every note snaps to one of 5 fixed loudness steps`, with ` (shows once fullpower is 0)` added
while Full Power is on. There is no call that prints every row at once: `steptable <note>` per key, and
`!stepkeys` counts them.

The calibration itself is the app's (the tablet's microphone measures each `calstrike`): it finds each key's
softest reliable strike and the point where it stops getting louder, picks the steps that are audibly distinct,
writes one `steptable` per key, then `velsteps N`, `fullpower 0` and `save`.

**Playing like a pianist (2.1.7)** (2026-12-04; `!compproto`, `!strikelag` and `!delaykeys` follow `!strays`;
`velsmooth`, `strikecomp`, `holdpwm`, `holdafter` and `strikebypass` follow `velsteps` in `dump`). Steven: "make it
sound like a real pianist", "optimize the softness of each key". Three switches, **all off by default**: with every
one at its default 2.1.7 plays exactly as 2.1.6. Their numbers come from the solenoid bench
(`tools/solenoid-bench/`). All are trusted-only on a claimed piano, like every write.

*Smooth loudness through the measured points* — `velsmooth 0|1`, saved (NVS `velSmooth`). Does something only with
`fullpower=0` and `velsteps` N of 2..8. A key with a `steptable` row of n points no longer snaps to a step:
velocity × `velmult` × `volume`/100 (clamped 1..127) gives a position x = (v − 1) / 126 × (n − 1) along the row,
and the PWM is the straight line between the two neighbouring row values. Velocity 1 strikes the row's first PWM,
127 its last, and it never goes down as velocity goes up. A flurry (as for the steps) adds (n − 1) / (N − 1) to x,
capped at the last point. Per-key force is still not applied on a key with a row. A key with no row maps
continuously over `min` (or `minblack`)..`max` with `velcurve`, then its per-key force, as `velsteps 0` does.
`humanvel` stays ignored. `velsmooth 0` is the 2.1.5 steps exactly. Replies
`  velsmooth = 1: loudness slides between a key's steps` / `  velsmooth = 0: every note snaps to a step`, with
` (shows with fullpower 0 and velsteps 2..8)` added when it cannot act yet. Refusal: `  velsmooth out of range (0 or 1)`.

*Every note sounds on time* — `strikecomp 0|1`, saved (NVS `strikeComp`), and `stepdelay`. A soft strike moves the
hammer slower, so it sounds later than a loud one. As real reproducing pianos do, every note is delayed by one fixed
lag L minus that note's own strike delay D, so notes sent together reach the strings together.

- `stepdelay <note> <d1> … <dN>` — that key's strike delay in ms (0..250) at each of its `steptable` PWMs, in the
  same order; N must equal the key's row length, and the key must have a row. `stepdelay <note>` prints it
  (`  stepdelay 60: 62 48 39 31`, or `  stepdelay 60: none`); `stepdelay <note> clear` (`  stepdelay 60 cleared`);
  `stepdelay clear` (`  stepdelay cleared: no key has strike delays`). Set:
  `  stepdelay 60 = 4 delays (saved by save or the auto-save)`. Setting or clearing a key's `steptable` row (or
  `steptable clear`) clears its delays. Saved by `save` or the 30 s auto-save (NVS blob `stepDly`). Refusals:
  `  usage: stepdelay <note> [d1..dN 0..250, one per step | clear] | stepdelay clear` and
  `  stepdelay refused: key <n> has no steptable row of that length`.
- **The lag** L is the largest delay in any key's row, capped at 150 ms (0 with no rows). Compensation is **in
  force** when `strikecomp=1`, `fullpower=0`, `velsteps` 2..8, L > 0 and `strikebypass=0`. `!strikelag` is L while
  in force, else 0; `!delaykeys` counts the keys with a delay row.
- In force, a NoteOn waits L − D, where D is the key's delay at the step the strike will use (between two steps
  with `velsmooth=1`, before any flurry lift); a key with no delay row waits L / 2. Its NoteOff waits what its NoteOn
  waited, so every note keeps its length. Per key the order never changes: an off always reaches the dispatcher
  before the next on of that key. Bluetooth notes, touch keys and the console's `note` all go through it.
- It is a delay line in front of the dispatcher: the hold watchdog, the minimum strike, the retrigger gap, the
  update lock-out and every other rule apply to a note as it leaves it. Up to 192 events wait at once; with the
  line full an event goes at once (a release is never held back). Every stop (`off`, `panic`, CC 120/121/123, the
  Bluetooth disconnect, an update, `restart`, `i2cwave stop`) drops what waits along with the coils; at an `i2cwave`
  start the waiting releases are sent first and the waiting strikes dropped.
- Replies: `  strikecomp = 1: every note waits 62 ms less its strike delay`, or
  `  strikecomp = 1 (not in force: needs fullpower 0, velsteps 2..8 and a stepdelay row)` (`; strikebypass is 1`
  added while bypassed); `  strikecomp = 0: every note goes at once`. Refusal: `  strikecomp out of range (0 or 1)`.
  Turning it off sends whatever waits to the dispatcher at once, in order; new notes then pass straight through.
- With compensation in force the reactive strip lights when the sound lands, the lag L after the note arrives
  (a key-up's fade waits the same); at a stop the waiting key-ups are applied and the waiting key-downs dropped.

*Playing live* — `strikebypass 0|1`, **live only**, like `ledrest`: never saved (not by `save`, not by the
auto-save), 0 at boot. While someone plays the piano live (the tablet's Keys tab, a MIDI keyboard) the lag would be
felt, so the app sends 1: compensation is not in force (`!strikelag=0`), new notes pass straight through, and
whatever waits goes at once, in order. `strikecomp` itself is untouched: at 0 compensation resumes for new notes.
Set over Bluetooth it **ends with the link that set it** (that connection drops: back to 0); set over USB it lasts
until a restart or `strikebypass 0`. The last writer owns it. Only `0` and `1` are accepted. Replies
`  strike bypass = 1 (live only, never saved; ends with this Bluetooth link)` (`until a restart` over USB);
refusal `  usage: strikebypass 0|1`.

*Less current once the key is down* — `holdpwm 0|200..4095` (0 = off, the default) and `holdafter 20..500` (ms,
default 80), both saved (NVS `holdPwm`, `holdAfter`). With `fullpower=0` and `holdpwm` above 0, a note struck above
`holdpwm` is rewritten to `holdpwm` once, `holdafter` ms after its strike, if it is still on. It never moves the hold
watchdog's anchor or any ceiling (the 2 s / 4 s limit counts from the strike, unchanged), is skipped during an
update, and is cancelled by anything that turns the coil off or strikes it again (a new strike gets its own drop).
Not applied to `fire`, `rawnote`, `calstrike` or the sweep. A failed write is retried on the next ticks, three
tries at most; then the coil simply stays at its strike level. Replies
`  holdpwm = 900: a key struck harder drops to it 80 ms after the strike` (` (shows once fullpower is 0)` added
under Full Power), `  holdpwm = 0: a struck key stays at its strike level`, `  holdafter = 80 ms` (` (holdpwm is 0:
no drop)` added while off). Refusals `  holdpwm out of range (0 or 200..4095)`, `  holdafter out of range
(20..500 ms)`. **Keep it off until the bench has watched `!i2cfails` with it on**: it adds one bus write per note —
the same count as the release cushion removed in 2.1.4 after it crashed the keys. This is not that (it acts while
the note is held, not after the release), but the bus load is the same, so it stays off until measured.

`status` adds two lines: `  pianist (2.1.7): velsmooth=… strikecomp=… lag=… ms in force (rows give …, … keys)
waiting=…` and `  hold drop: …`.

**The hybrid (2.1.8)** (2026-12-05; `!hybridproto`, `!i2cfix`, `!strayfix` and `!chipfix` follow `!calat`; `strikewin`,
`topfull` and `i2cguard` follow `strikebypass` in `dump`). Three switches, **all off by default**: with every one at its
default 2.1.8 plays exactly as 2.1.7. All are saved (NVS `strikeWin`, `topFull`, `i2cGuard`) and trusted-only on a
claimed piano, like every write.

Why. On 2026-12-05 Steven ran the Brooks piano with Full power off (the calibrated loudness steps, which strike and
hold every note on PWM). The boards crashed: they stopped working and a whole board's channel lights glowed. With Full
power on it never crashes. The cause is the one known since October: PWM switches each sounding coil about 1,500 times a
second, every edge kicks the shared wiring, and I2C messages sent meanwhile arrive garbled. A PCA9685 that takes a
garbled message can switch on outputs nobody asked for, or change its own mode, and it stays that way. The firmware only
noticed a board that stops answering; a board that answers but holds the wrong state went unnoticed.

Steven asked for a hybrid: full power wherever it can be, PWM only where a soft note needs it.

- `strikewin 0|40..300` — PWM only for the strike. A note's loudness is decided while the hammer is thrown, in about
  the first tenth of a second. With `fullpower=0` and `strikewin` W above 0, a note struck below full (PWM under 4095)
  is rewritten to FULL_ON once, W ms after its strike, if it is still on, and held from then on as Full power holds
  it, with no switching. The listening calibration strikes for 100 ms, so `strikewin 100` reproduces each measured
  level. The rules are the hold drop's: it never moves the hold watchdog's anchor or any ceiling, is skipped during an
  update, is tried three times at most (then the note stays on PWM), is cancelled by anything that turns the coil off
  or strikes it again (a new strike gets its own window), and is never applied to `fire`, `rawnote`, `calstrike` or
  the sweep. **It takes precedence over `holdpwm`**: while `strikewin` is above 0 the hold drop is not scheduled. A
  strike already at full gets none. Replies `  strikewin = 100 ms: a soft key goes to full power 100 ms after its
  strike` (` (holdpwm not used while this is on)` added when `holdpwm` is set, ` (shows once fullpower is 0)` under
  Full Power), `  strikewin = 0: a key is held at its strike level`. Refusal `  strikewin out of range (0 or 40..300 ms)`.
- `topfull 0|1` — the loudest step at plain full power. A calibrated key's top step is the softest PWM within 1 dB
  of its loudest, usually well under 4095, so even loud notes switched. With `fullpower=0`, `velsteps` 2..8 and
  `topfull=1`, a note at the top of its row strikes at 4095 (FULL_ON) instead of the row's top PWM: snapping, the
  band that maps to the last step; with `velsmooth=1`, any position within half a step of the top; a key with no row,
  the top band (or within half a band of the top, smooth). After the flurry lift, before per-key force; everything
  below the top is unchanged. Replies `  topfull = 1: the top loudness step strikes at full power` (` (shows with
  fullpower 0 and velsteps 2..8)` added when it cannot act), `  topfull = 0: the top step strikes at its own PWM`.
  Refusal `  topfull out of range (0 or 1)`.
- `i2cguard 0|1` — read back what was written, and look for outputs that should not be on. With it on, every coil
  write (strike, OFF, the after-strike rewrite, `fire`, `rawnote`, the sweep) is read back; a write that landed wrong
  is written and read again, three attempts in all, and counted in `!i2cfix`. An OFF that never reads back right
  stays owed and is retried every 10 ms, as a failed OFF always was; if the read-back itself fails, the write's
  acknowledgement stands, as before. A scrub reads one board every 100 ms (each board about every 0.7 s): an output
  the firmware believes off that is not off, or any unwired output that is not off, is switched off at once
  (`!strayfix`); a board whose mode or PWM frequency register reads wrong on two turns in a row is re-initialised
  (every channel off, `!chipfix`) — never on one read alone. A failed read changes nothing. The scrub only ever
  switches off, so it runs during an update too. Replies `  i2cguard = 1: every coil write is read back, and the
  boards are scrubbed for stray outputs`, `  i2cguard = 0: writes as before, no read-back`. Refusal
  `  i2cguard out of range (0 or 1)`. Cost at 400 kHz: about 0.16 ms more bus time per checked write, about 1.8 ms
  per scrub turn (one board), about 1.8 % of the bus.

`status` adds `  hybrid (2.1.8): strikewin=… topfull=… i2cguard=… fixed: writes=… strays=… chips=… readfails=…`
(`readfails` counts failed reads, kept apart from `!i2cfails`, which still counts only failed writes).

**`get <name>`** prints the single `name=value` line for any name in the list above
(including the `!` facts), or `  unknown setting` for anything else. The name may be given
with or without its `!`; a fact is always answered as `!name=value` (`get fw` and
`get !fw` both print `!fw=…`). The app uses `get`
after each write to show what the piano actually holds, and `dump` on connect and after
a preset.

`dump` and `get` are the only firmware output that starts a line at column 0 with
`name=`: the app reads every line matching `^!?[a-z][a-z0-9_]*=` as a value, so all other
replies stay indented or `[tagged]`. As built, one table in `main.cpp` drives both
commands in the order above; `keyforce_white` / `keyforce_black` are the mean multiplier
over the white / black keys of MIDI 24..107.

Both commands are plain console commands: they also work over USB serial and are
listed in `help`.

## 5. Allow-list over Bluetooth

**Default deny** (corrected 2026-10-01: the list below is what is *allowed*; everything
else is refused). Allowed over NUS: `name value` for every tunable in `dump` except
`keyforce_white` / `keyforce_black`; `minwhite` (the same variable as `min`); and the
commands `status`, `dump`, `get`, `help`, `?`, `off`, `broadcast`, `panic`, `save`,
`ledtest`, `testmin`, `testmax`, `note`, `restart` (from 2.1.1), `steptable` and `calstrike`
(from 2.1.5), `stepdelay` (from 2.1.7), and the presets `soft`, `cinematic`, `expressive`, `snappy`. A line's command is its
first word, compared exactly. The tunables added since 2.1.2 (`ledcolor`, `ledtint`, `ledfade`,
`ledambient`, `ledrest`, `velsteps`, and from 2.1.7 `velsmooth`, `strikecomp`, `holdpwm`, `holdafter`,
`strikebypass`, and from 2.1.8 `strikewin`, `topfull`, `i2cguard`) are in `dump`, so they are allowed with the rest. `softrelease`,
`releasepwm` and `releasems` (removed in 2.1.4) stay allowed only so they answer `  unknown — …`
rather than this refusal. The list in code is `kAllowed` in `src/ble_console.cpp`.

`restart` (docs/SMART_PLUG.md rule 10) makes the piano quiescent the way an update does —
queued notes dropped, every coil released through the verified all-off, pedal up, strip
dark, energizing inhibited — replies `  restarting` and resets the controller 200 ms later
(the next boot reads `!reset=software`); it is refused with `  refused — updating firmware`
while an update runs and `  refused — this firmware has not confirmed itself yet` while
`!ota=pending`, and on a claimed piano it needs a trusted connection (docs/BLE_LOCK.md). It closes the Bluetooth links itself right before the reset, so the app sees the drop at once. It does not save: settings changed in the last 30 s are kept only if `save` is sent first.

Everything else — known or not — is refused over NUS with the reply
`  refused over Bluetooth — use the USB console` (after the `> line` echo), so a command
added to the firmware later stays bench-only until someone allows it. Today that refuses
`fire`, `rawnote`, `sweep`, `pwm`, `ramp`, `reset`, `blereset`, `pedaltest`, `keyforce`,
`keyforce_all`, `keyforce_white`, `keyforce_black`, `waterfall` and any unknown word.
(Bench and destructive commands stay at the bench; per-key force is not in scope for the
app yet.)

The check is in the NUS path before `handleLine`, and `handleLine(line, SRC_BLE)` checks
again; the serial path is unchanged.

**Reply wording is part of the contract** (added 2026-10-01). The app treats any reply line
containing `out of range`, `usage:`, `unknown` or `refused` (any case) as a refusal of its
last write. Every refusal of a setting write or of a command's arguments that is reachable
over NUS contains one of those words (2.0.0 fixed `ledmode` and `reactcolor`, which did
not), and no success reply contains them. Two runtime failures do not use them and so are
not shown as refusals by the app: `testmin`/`testmax` on a key whose power board is offline
(`  no board for that note …`) and a failed NVS open on `save` (`[settings] save FAILED …`).

## 6. Persistence and side effects (unchanged, but the app relies on them)

- The 30-second auto-save persists changes (never `ledtint` or `ledrest`, which are live only); the four presets save immediately. The app
  sends `save` when the user leaves its settings screen after changing something, so a
  piano powered off within 30 s still keeps the change.
- `volume` below 100 turns Full Power off; `panic` turns it on; `hold` clamps to
  50–4000. The app always re-reads after writing, so these side effects show up.
- `ledcount` changes the mapping live but the clock-out length only after a reboot; the
  reply already says so and the app shows it.

## 7. Acceptance (bench, with the app or `nRF Connect`)

1. Connect over MIDI as before; discover services: NUS is present; MIDI still plays.
2. Subscribe to TX, write `dump\n` to RX: the full list arrives, ending with `end`, in
   under 300 ms at MTU 255.
3. Write `ledbright 40\n`: serial and TX both show `  LED brightness = 40/255 (15%)`;
   `get ledbright` → `ledbright=40`.
4. Write `fire 0 0 4095\n` over NUS: refused; nothing fires. Same line over USB serial
   still works.
5. Send 50 lines in one write burst: no line lost, no watchdog trip, MIDI playback
   continues in time throughout.
6. Disconnect mid-`dump`: no crash; TX ring discarded; next connect starts clean.
7. Unsubscribe from TX and send `status`: serial still prints; nothing is queued.

## 8. Things found while reading, to fix in the same change

All fixed in 2.0.0 (and `ledtail` now accepts 0..255, the range `dump` reports, instead of
0..299 into a `uint8_t`; `decay`/`rainspeed` stay 1..40 and the AMOLED slider goes to 40).

- `testmax` behaves like `testmin`: `bool wantMax = (line[4] == 'a');` checks index 4,
  which is `m` in both words (`src/main.cpp` ~1041).
- `help` says `keyforce` takes 0.0..2.0; the code accepts 0..4.
- `decay` and `rainspeed` accept 1..40 over serial while the AMOLED slider and the
  `AppState` comments say 1..20; pick one.
- `pedalon 0` calls `pedal_release()` after clearing the flag, so the servo is not
  driven up; release first, then clear.
- `settings.h` says settings save on BLE disconnect; they do not (`main.cpp` ~1496).

## 9. Feature detection on the app side

The app treats the piano as "settings-capable" only if NUS is present **and** `dump`
returns `!proto=1 … end` within 2 s. Older firmware (no NUS, or `unknown command`)
keeps working exactly as before; the app simply hides its piano-settings section.
