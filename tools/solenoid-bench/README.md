# Solenoid bench

Measures what the piano's solenoids can really do: loudness against force (PWM), strike delay,
the strike delay at each calibrated loudness step (TS, for firmware 2.1.7's `stepdelay`),
repeatability, pulse-length control, fast repetition, hold force, chord sag and (optionally) heat
drift. A USB cable to the controller, the Mac's microphone near the strings. Every raw number is kept.

## Setup (once)

    cd firmware/tools/solenoid-bench
    python3 -m venv .venv
    .venv/bin/pip install -r requirements.txt

macOS asks for microphone permission for the Terminal the first time.

## Before a real run: the tablet's power watch

The tablet watches the 24 V supply's draw and cuts it when a coil draws with no note sent. Strikes sent over
USB are exactly that, so with the tablet connected the bench would trip a fault cut and a 10-minute cool-down.
For the bench only: on the tablet, Piano › Power plug › switch off "Switch the 24 V with the plug", and plug the
supply straight into the wall. The smart plug then protects nothing, so stay at the piano, and switch the setting
back on (supply back on the plug) as soon as the bench ends. The bench prints both reminders.

## Run

    .venv/bin/python bench.py --quick              # 12 keys, every test; TS on all 84 (about 19 min)
    .venv/bin/python bench.py --full               # T1/T2 on all 84 keys, the rest on the 12
    .venv/bin/python bench.py --keys 60-69 --tests T1,T5
    .venv/bin/python bench.py --quick --thermal    # adds T9 (60 strikes of middle C)
    .venv/bin/python bench.py --quick --keep-audio # also saves session.wav

`--port /dev/cu.usbmodemXXXX` if more than one USB serial device is plugged in;
`--audio-device` to pick a microphone. Ctrl-C stops safely at any time.

Results go to `results/<timestamp>/`: `report.html` (open it in a browser), `summary.json`,
`raw.jsonl` (every strike) and, after TS, `delays.json`. The top of the report says what to set
(`gap`, `holdpwm`, `holdafter`, pulse length or PWM for soft notes, the I2C verdict) with the
numbers behind each; the bench sets none of them.

TS needs the tablet's loudness-step calibration (`steptable` rows); with none it is skipped.

## Writing the strike delays (firmware 2.1.7)

    .venv/bin/python bench.py --write-delays results/<timestamp>/delays.json

Strikes nothing. Needs `!compproto=1`. Asks you to type `write`. For each key it checks that the
piano's `steptable` row is still the one measured (otherwise the key is skipped: the calibration
changed), sends `stepdelay <note> <d…>`, reads it back, then `save`. It never sends `strikecomp`,
`velsmooth`, `holdpwm` or any other setting: turning compensation on is your decision.

## Without the piano

    .venv/bin/python bench.py --simulate    # whole bench against a built-in fake piano, real report,
                                            # then a simulated --write-delays
    .venv/bin/python bench.py --selftest    # checks the analysis and the safety rules on the fake

## Safety

Read `safety.py`. Only `Energizer.energize()` drives a coil: at most 1000 ms on (and 300 ms under the
firmware's `hold` watchdog), then a rest of at least twice the on-time and 250 ms; more than one key
only in the chord test (at most 10 keys, 150 ms). `off` is sent and confirmed on every exit. The
I2C failure and watchdog-trip counters are read before and after every test; any rise stops the
bench. Keys that stay silent at full force three times are not struck again; keys on a MISSING
board are never struck. Measuring, the bench sends only `rawnote`, `off`, `get`, `dump` and
`steptable <note>` (a read), and changes no setting; only `--write-delays` sends `stepdelay` and
`save` (`piano_console.py`, the two allow-lists).
