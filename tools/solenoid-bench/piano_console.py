# ============================================================================
#  Player Piano - ESP32-S3 self-playing acoustic piano
#  Copyright (c) 2026 Steven Jin <stevenjin20090101@gmail.com>
#  Original author & creator: Steven Jin.
#  Licensed under the MIT License (see LICENSE). This copyright and attribution
#  notice MUST be preserved in all copies or substantial portions of the work.
#  Authorship provenance (Ed25519 fingerprint): eab16a502f679465  - see PROVENANCE.md
# ============================================================================
# Solenoid bench: the clock and the USB console.
#
# The console (src/main.cpp handleLine) echoes every line as "> line", then
# replies. The replies the bench relies on:
#   rawnote <midi> <pwm>  ->  "  rawnote 60 pwm=4096 → OK"   (or "→ no board for note")
#   off                   ->  "  all keys released (per-board + ALLCALL)"
#   get <name>            ->  "!name=value" (a fact) or "name=value"
#   dump                  ->  every row, then "end"
#   while a firmware update runs, a coil command gets "  refused — updating firmware"
#
# The bench may send nothing else: Console.send() refuses any other line, so
# no bug elsewhere can send save, panic, reset, sweep, fullpower or a setting.

from __future__ import annotations

import queue
import re
import threading
import time
from typing import Callable, List, Optional, Tuple

# Measuring (the default): strikes, `off`, and reads.
ALLOWED = re.compile(r"^(rawnote \d{1,3} \d{1,4}|off|dump|get [a-z0-9_]+|steptable \d{1,3})$")
# --write-delays: strikes nothing; reads, the strike-delay rows, and `save`.
WRITE_ALLOWED = re.compile(r"^(dump|get [a-z0-9_]+|steptable \d{1,3}|stepdelay \d{1,3}( \d{1,3}){0,8}|save)$")
NOTE_IN_LINE = re.compile(r"^(?:steptable|stepdelay|rawnote) (\d+)")
SAVE_REPLY = re.compile(r"\[settings\] (saved to NVS|save FAILED)")
RAWNOTE_REPLY = re.compile(r"rawnote (\d+) pwm=(\d+) \S+ (OK|no board for note)")
REFUSED = re.compile(r"refused", re.IGNORECASE)   # also "[fire] REFUSED — energize inhibited"
OFF_REPLY = "all keys released"


class BenchStop(Exception):
    """Stop the whole bench (after releasing every key). The message is a
    finding for the report."""


# ---- clocks ----------------------------------------------------------------

class RealClock:
    def now_ns(self) -> int:
        return time.monotonic_ns()

    def sleep(self, s: float) -> None:
        if s > 0:
            time.sleep(s)

    def sleep_until(self, t_ns: int) -> None:
        # Sleep most of the way, then spin the last 2 ms: time.sleep on macOS
        # can overshoot by a millisecond, which matters for 6 ms pulses.
        while True:
            left = (t_ns - time.monotonic_ns()) / 1e9
            if left <= 0:
                return
            if left > 0.003:
                time.sleep(left - 0.002)


# ---- links: the byte pipe under the console ---------------------------------

class SerialLink:
    """The controller's USB console. Opened once, DTR and RTS held low (the
    S3's USB serial can reset when they toggle), kept open for the run."""

    def __init__(self, port: str, baud: int = 115200):
        import serial  # pyserial
        self._ser = serial.Serial()
        self._ser.port = port
        self._ser.baudrate = baud
        self._ser.timeout = 0.05
        self._ser.dtr = False
        self._ser.rts = False
        self._ser.open()
        self._q: "queue.Queue[Tuple[int, str]]" = queue.Queue()
        self._stop = False
        self._buf = b""
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def _reader(self) -> None:
        while not self._stop:
            try:
                data = self._ser.read(256)
            except Exception:
                break
            if not data:
                continue
            now = time.monotonic_ns()
            self._buf += data
            while b"\n" in self._buf:
                line, self._buf = self._buf.split(b"\n", 1)
                self._q.put((now, line.decode("utf-8", "replace").rstrip("\r")))

    def write(self, line: str) -> int:
        self._ser.write((line + "\n").encode("ascii"))
        self._ser.flush()
        return time.monotonic_ns()

    def get(self, timeout: float) -> Optional[Tuple[int, str]]:
        try:
            return self._q.get(timeout=max(timeout, 0.0))
        except queue.Empty:
            return None

    def close(self) -> None:
        self._stop = True
        try:
            self._ser.close()
        except Exception:
            pass


# ---- the console ------------------------------------------------------------

class Console:
    def __init__(self, link, clock, log: Optional[Callable[[str], None]] = None, write_mode: bool = False):
        self.allowed = WRITE_ALLOWED if write_mode else ALLOWED
        self.link = link
        self.clock = clock
        self.lines: List[Tuple[int, str]] = []    # every line received, with its arrival time
        self.sent: List[Tuple[int, str]] = []     # every line sent
        self.log = log or (lambda s: None)

    def send(self, line: str) -> int:
        m = NOTE_IN_LINE.match(line)
        if not self.allowed.match(line) or (m and int(m.group(1)) > 127):
            raise ValueError(f"the bench never sends {line!r}" +
                             (" while measuring" if self.allowed is ALLOWED else " while writing delays"))
        t = self.link.write(line)
        self.sent.append((t, line))
        return t

    def _pump(self, timeout: float) -> bool:
        item = self.link.get(timeout)
        if item is None:
            return False
        self.lines.append(item)
        if not item[1].startswith("> "):
            self.log(item[1])
        return True

    def drain(self) -> None:
        while self._pump(0.0):
            pass

    def wait_line(self, pred: Callable[[str], bool], start: int, timeout: float) -> Optional[int]:
        """Index of the first line at or after `start` (not an echo) that
        satisfies `pred`, waiting up to `timeout` seconds."""
        deadline = self.clock.now_ns() + int(timeout * 1e9)
        i = start
        while True:
            while i < len(self.lines):
                text = self.lines[i][1]
                if not text.startswith("> ") and pred(text):
                    return i
                i += 1
            left = (deadline - self.clock.now_ns()) / 1e9
            if left <= 0:
                return None
            self._pump(min(left, 0.05))

    def get(self, name: str, timeout: float = 2.0) -> Optional[str]:
        self.drain()
        start = len(self.lines)
        self.send(f"get {name}")
        pat = re.compile(rf"^!?{re.escape(name)}=(.*)$")
        i = self.wait_line(lambda s: bool(pat.match(s.strip())), start, timeout)
        if i is None:
            return None
        return pat.match(self.lines[i][1].strip()).group(1)

    def ask(self, line: str, pattern, timeout: float = 2.0):
        """Send one line; the first reply matching `pattern` (a regex match), or None."""
        self.drain()
        start = len(self.lines)
        self.send(line)
        i = self.wait_line(lambda s: bool(pattern.search(s)), start, timeout)
        return None if i is None else pattern.search(self.lines[i][1])

    def steptable(self, note: int) -> Optional[List[int]]:
        """The key's calibrated step PWMs, [] when not calibrated, None when no answer."""
        m = self.ask(f"steptable {note}", re.compile(rf"steptable {note}: ([\d ]+|not calibrated)\s*$"))
        if m is None:
            return None
        return [] if m.group(1).startswith("not") else [int(x) for x in m.group(1).split()]

    def dump(self, timeout: float = 3.0) -> dict:
        self.drain()
        start = len(self.lines)
        self.send("dump")
        end = self.wait_line(lambda s: s.strip() == "end", start, timeout)
        rows = {}
        for _, text in self.lines[start:end if end is not None else len(self.lines)]:
            s = text.strip()
            if "=" in s and not s.startswith(">"):
                k, v = s.split("=", 1)
                rows[k] = v
        return rows

    def all_off(self, tries: int = 3) -> bool:
        """Send `off` and wait for its reply. True once confirmed."""
        for _ in range(tries):
            self.drain()
            start = len(self.lines)
            try:
                self.send("off")
            except Exception:
                continue
            if self.wait_line(lambda s: OFF_REPLY in s, start, 2.0) is not None:
                return True
        return False

    def wait_console(self, timeout: float = 10.0) -> Optional[str]:
        """After opening the port (which may reset the controller): ask
        `get fw` once a second until it answers."""
        deadline = self.clock.now_ns() + int(timeout * 1e9)
        while self.clock.now_ns() < deadline:
            fw = self.get("fw", timeout=1.0)
            if fw:
                return fw
        return None
