# ============================================================================
#  Player Piano - ESP32-S3 self-playing acoustic piano
#  Copyright (c) 2026 Steven Jin <stevenjin20090101@gmail.com>
#  Original author & creator: Steven Jin.
#  Licensed under the MIT License (see LICENSE). This copyright and attribution
#  notice MUST be preserved in all copies or substantial portions of the work.
#  Authorship provenance (Ed25519 fingerprint): eab16a502f679465  - see PROVENANCE.md
# ============================================================================
# Solenoid bench: --write-delays. Writes a TS run's delays.json to the piano as
# `stepdelay <note> <d1..dN>` rows (firmware 2.1.7, docs/BLE_SETTINGS.md
# "Playing like a pianist"), reads each back, then `save`.
#
# It strikes nothing and changes nothing else: the console it gets only sends
# reads, stepdelay and save (piano_console.WRITE_ALLOWED). Turning the
# compensation on (`strikecomp 1`) stays a person's decision.

from __future__ import annotations

import json
import re
from typing import Callable, Dict

from piano_console import SAVE_REPLY, BenchStop, Console

NEEDS = "this piano's firmware has no strike-delay compensation yet (needs 2.1.7)"


def run(console: Console, path: str, ask: Callable[[str], str] = input,
        say: Callable[[str], None] = print) -> int:
    with open(path) as f:
        doc = json.load(f)
    rows: Dict[int, Dict] = {int(k): v for k, v in doc.get("keys", {}).items()}
    if console.get("compproto") != "1":
        raise BenchStop(NEEDS)
    if not rows:
        say("delays.json has no keys to write.")
        return 1
    say(f"{path}: strike delays for {len(rows)} keys, lag {doc.get('lag_ms')} ms "
        f"(measured on firmware {doc.get('firmware')}).")
    say("This writes one `stepdelay` row per key and then `save`. It changes no other setting and "
        "does not turn compensation on (that is `strikecomp 1`, your decision).")
    if ask("Type write to write them: ").strip().lower() != "write":
        say("Nothing written.")
        return 1

    written, skipped, failed = [], {}, {}
    for k in sorted(rows):
        want_pwms, delays = rows[k]["pwms"], [int(d) for d in rows[k]["delays"]]
        have = console.steptable(k)
        if have is None:
            failed[k] = "no answer to `steptable`"
            continue
        if have != want_pwms:
            skipped[k] = (f"the calibration changed since the bench measured it (piano {have or 'none'}, "
                          f"measured {want_pwms})")
            continue
        if len(delays) != len(have) or not all(0 <= d <= 250 for d in delays):
            failed[k] = f"delays.json row {delays} does not fit"
            continue
        m = console.ask(f"stepdelay {k} " + " ".join(map(str, delays)),
                        re.compile(rf"stepdelay {k} = (\d+) delays|stepdelay refused|usage: stepdelay"))
        if m is None or not m.group(0).startswith(f"stepdelay {k} ="):
            failed[k] = "refused" if m else "no reply"
            continue
        back = console.ask(f"stepdelay {k}", re.compile(rf"stepdelay {k}: ([\d ]+|none)\s*$"))
        got = [] if back is None or back.group(1).startswith("none") else [int(x) for x in back.group(1).split()]
        if got != delays:
            failed[k] = f"read back {got or 'nothing'}, wrote {delays}"
            continue
        written.append(k)

    saved = None
    if written:
        m = console.ask("save", SAVE_REPLY, timeout=5.0)
        saved = bool(m and m.group(1) == "saved to NVS")
    for k, why in skipped.items():
        say(f"  key {k} skipped: {why}")
    for k, why in failed.items():
        say(f"  key {k} FAILED: {why}")
    say(f"Written {len(written)}, skipped {len(skipped)}, failed {len(failed)}. "
        f"Saved: {'yes' if saved else 'NO' if written else 'nothing to save'}.")
    say(f"Piano now: strikelag={console.get('strikelag')} ms (0 until strikecomp is on), "
        f"delaykeys={console.get('delaykeys')}.")
    return 0 if not failed and (saved or not written) else 3
