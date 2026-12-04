# ============================================================================
#  Player Piano - ESP32-S3 self-playing acoustic piano
#  Copyright (c) 2026 Steven Jin <stevenjin20090101@gmail.com>
#  Original author & creator: Steven Jin.
#  Licensed under the MIT License (see LICENSE). This copyright and attribution
#  notice MUST be preserved in all copies or substantial portions of the work.
#  Authorship provenance (Ed25519 fingerprint): eab16a502f679465  - see PROVENANCE.md
# ============================================================================
# Solenoid bench: the safety layer. Read this file before running the bench.
#
# Energizer.energize() is the ONLY code that sends a non-zero `rawnote`.
# It enforces the brief's rules 1, 2, 5 and 6 itself:
#   1. on-time (and the whole pattern) at most 1000 ms, and below the
#      firmware's own hold watchdog with a margin; then a rest of at least
#      twice the on-time and at least 250 ms before that key is struck again
#      (it waits for the rest rather than striking early);
#   2. more than one key only inside chord_mode() (the chord test), at most
#      10 keys, at most 150 ms;
#   5. a key marked dead is never struck again;
#   6. a key on a MISSING board is never struck.
# Every strike is released in a `finally`, and every reply is checked: a
# missing or refused reply releases everything and stops the bench.
#
# ExitGuard covers rule 3 (`off`, confirmed, on every exit path) and
# CounterGuard rule 4 (i2cfails / trips must not rise).

from __future__ import annotations

import atexit
import contextlib
import signal
import sys
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from piano_console import RAWNOTE_REPLY, REFUSED, BenchStop, Console

KEY_MIN, KEY_MAX = 24, 107
MAX_ON_MS = 1000
MIN_REST_MS = 250
REST_FACTOR = 2
MAX_CHORD_KEYS = 10
MAX_CHORD_ON_MS = 150
HOLD_MARGIN_MS = 300          # stay this far under the firmware's `hold` watchdog
PWM_FULL = 4096


@dataclass
class Strike:
    keys: List[int]
    segments: List[Tuple[int, int]]          # (pwm, ms) as asked
    t_seg_ns: List[int] = field(default_factory=list)   # host stamp of each segment's first write
    t_release_ns: int = 0                    # host stamp of the last release write
    on_ms: float = 0.0                       # energized time asked for
    achieved_on_ms: float = 0.0              # energized time from the host's stamps

    @property
    def t_cmd_ns(self) -> int:
        return self.t_seg_ns[0]


class Energizer:
    def __init__(self, console: Console, clock, hold_ms: int):
        self.console = console
        self.clock = clock
        self.max_on_ms = min(MAX_ON_MS, hold_ms - HOLD_MARGIN_MS)
        self.next_ok_ns: Dict[int, int] = {}
        self.dead: set = set()
        self.missing: set = set()
        self._chord_ok = False
        self.strikes = 0
        self.history: List[Tuple[Tuple[int, ...], int, int, float]] = []   # (keys, first write, release, on ms)

    @contextlib.contextmanager
    def chord_mode(self):
        self._chord_ok = True
        try:
            yield
        finally:
            self._chord_ok = False

    def check(self, keys: Sequence[int], segments: Sequence[Tuple[int, int]]) -> float:
        """Raise ValueError if this strike breaks a rule; return its on-time."""
        keys = list(keys)
        if not keys or len(set(keys)) != len(keys):
            raise ValueError("keys must be distinct and not empty")
        for k in keys:
            if not KEY_MIN <= k <= KEY_MAX:
                raise ValueError(f"key {k} is outside {KEY_MIN}..{KEY_MAX}")
            if k in self.dead:
                raise ValueError(f"key {k} is marked dead")
            if k in self.missing:
                raise ValueError(f"key {k} is on a missing board")
        if not segments or segments[0][0] <= 0 or segments[-1][0] <= 0:
            raise ValueError("a pattern starts and ends energized")
        for pwm, ms in segments:
            if not (0 <= pwm <= PWM_FULL) or ms <= 0:
                raise ValueError(f"bad segment {(pwm, ms)}")
        on_ms = float(sum(ms for pwm, ms in segments if pwm > 0))
        span_ms = float(sum(ms for _, ms in segments))
        if on_ms > self.max_on_ms or span_ms > self.max_on_ms:
            raise ValueError(f"pattern of {span_ms:.0f} ms is over the {self.max_on_ms} ms limit")
        if len(keys) > 1:
            if not self._chord_ok:
                raise ValueError("more than one key outside the chord test")
            if len(keys) > MAX_CHORD_KEYS:
                raise ValueError(f"chord of {len(keys)} keys is over {MAX_CHORD_KEYS}")
            if span_ms > MAX_CHORD_ON_MS:
                raise ValueError(f"chord of {span_ms:.0f} ms is over {MAX_CHORD_ON_MS} ms")
        return on_ms

    def energize(self, keys: Sequence[int], segments: Sequence[Tuple[int, int]]) -> Strike:
        """Strike `keys` together with the pattern `segments` [(pwm, ms), ...]
        (pwm 0 = released for that long), then release them. Blocks until
        every key is released and every reply is checked."""
        keys = list(keys)
        on_ms = self.check(keys, segments)

        # Rule 1: wait out each key's rest.
        ready = max([self.next_ok_ns.get(k, 0) for k in keys])
        if ready > self.clock.now_ns():
            self.clock.sleep_until(ready)

        strike = Strike(keys=keys, segments=list(segments), on_ms=on_ms)
        self.console.drain()
        first_line = len(self.console.lines)
        sent: List[Tuple[int, int]] = []
        energized_ns = 0.0
        try:
            t_seg = None
            for pwm, ms in segments:
                t_seg = None
                for k in keys:
                    t = self.console.send(f"rawnote {k} {pwm}")
                    sent.append((k, pwm))
                    t_seg = t if t_seg is None else t_seg
                strike.t_seg_ns.append(t_seg)
                self.clock.sleep_until(t_seg + int(ms * 1e6))
                if pwm > 0:
                    energized_ns += self.clock.now_ns() - t_seg
        finally:
            # Release, whatever happened above (an exception, Ctrl-C).
            for k in keys:
                try:
                    strike.t_release_ns = self.console.send(f"rawnote {k} 0")
                    sent.append((k, 0))
                except Exception:
                    pass
            end = strike.t_release_ns or self.clock.now_ns()
            for k in keys:
                self.next_ok_ns[k] = end + int(max(REST_FACTOR * on_ms, MIN_REST_MS) * 1e6)
        strike.achieved_on_ms = round(energized_ns / 1e6, 2)
        self.strikes += 1
        if strike.t_seg_ns:
            self.history.append((tuple(keys), strike.t_seg_ns[0], end, on_ms))
        self._confirm(sent, first_line)
        return strike

    def _confirm(self, sent: List[Tuple[int, int]], first_line: int) -> None:
        """One OK reply per rawnote line, in order. Anything else: release
        everything and stop."""
        i = first_line
        for k, pwm in sent:
            j = self.console.wait_line(lambda s: bool(RAWNOTE_REPLY.search(s) or REFUSED.search(s)),
                                       i, 2.0)
            if j is None:
                self.console.all_off()
                raise BenchStop(f"no reply to `rawnote {k} {pwm}`: released everything and stopped")
            text = self.console.lines[j][1]
            if REFUSED.search(text):
                self.console.all_off()
                raise BenchStop(f"the piano refused a strike ({text.strip()}); "
                                "a firmware update may be running")
            m = RAWNOTE_REPLY.search(text)
            if int(m.group(1)) != k or int(m.group(2)) != pwm:
                self.console.all_off()
                raise BenchStop(f"reply out of order: expected rawnote {k} {pwm}, got {text.strip()!r}")
            if m.group(3) != "OK":
                if pwm != 0:
                    self.missing.add(k)       # never struck again (rule 6)
                else:
                    self.console.all_off()
                    raise BenchStop(f"release of key {k} not confirmed ({text.strip()})")
            i = j + 1


class ExitGuard:
    """Rule 3: `off`, confirmed, on every exit: normal end, exception,
    Ctrl-C, SIGTERM/SIGHUP (turned into exceptions so `finally` runs) and
    atexit as the last net."""

    def __init__(self, console: Console, say=print):
        self.console = console
        self.say = say
        self.done = False
        self.confirmed: Optional[bool] = None
        atexit.register(self.release_all)
        for sig in (signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, self._on_signal)

    def _on_signal(self, signum, _frame):
        raise SystemExit(128 + signum)

    def release_all(self) -> bool:
        if self.done:
            return bool(self.confirmed)
        # A second Ctrl-C must not cut the release short.
        old = signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            ok = self.console.all_off(tries=3)
            self.confirmed = ok
            self.done = True
            if ok:
                self.say("All keys released (the piano confirmed `off`).")
            else:
                self.say("WARNING: the piano did not confirm `off`. Switch the piano's 24 V "
                         "power off now and check that no key is held down.")
            return ok
        finally:
            signal.signal(signal.SIGINT, old)


class CounterGuard:
    """Rule 4: read !i2cfails and !trips before and after every test block.
    Any rise releases everything and stops the bench."""

    def __init__(self, console: Console):
        self.console = console
        self.history: List[Dict] = []
        self.last: Optional[Tuple[int, int]] = None

    def read(self) -> Tuple[int, int]:
        f = self.console.get("i2cfails")
        t = self.console.get("trips")
        if f is None or t is None:
            self.console.all_off()
            raise BenchStop("the piano stopped answering `get i2cfails` / `get trips`")
        return int(f), int(t)

    def check(self, where: str) -> None:
        now = self.read()
        self.history.append({"where": where, "i2cfails": now[0], "trips": now[1]})
        if self.last is not None and (now[0] > self.last[0] or now[1] > self.last[1]):
            self.console.all_off()
            raise BenchStop(
                f"{where}: I2C failures went {self.last[0]} -> {now[0]}, watchdog trips "
                f"{self.last[1]} -> {now[1]}. The bench released every key and stopped. "
                "PWM switching upsetting the power boards' I2C bus is the known risk on this "
                "hardware.")
        self.last = now
