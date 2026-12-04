# ============================================================================
#  Player Piano - ESP32-S3 self-playing acoustic piano
#  Copyright (c) 2026 Steven Jin <stevenjin20090101@gmail.com>
#  Original author & creator: Steven Jin.
#  Licensed under the MIT License (see LICENSE). This copyright and attribution
#  notice MUST be preserved in all copies or substantial portions of the work.
#  Authorship provenance (Ed25519 fingerprint): eab16a502f679465  - see PROVENANCE.md
# ============================================================================
# Solenoid bench: a fake piano for --simulate and --selftest.
#
# A virtual clock (no real waiting), a fake console that answers like
# src/main.cpp handleLine, and fake audio synthesized on demand from the
# strikes it heard, with background noise and music that comes and goes.
#
# The key model is deliberately simple:
#   drive u = pwm/4096 x (pulse length / Lsat)^0.8 (capped at 1) x chord sag
#   no sound below u_floor; level rises from (top - range) at u_floor to top
#   at u_sat; delay falls from d_soft to d_hard over the same span.
#   A second strike sooner than the key's repeat gap is weaker or silent.
#   A key stays down while the drive stays at or above its hold PWM; the
#   damper falls 30 ms after the key comes up (never, for keys 89 and up).

from __future__ import annotations

import math
import random
import re
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

from analysis import FS, f0

PWM_FULL = 4096


class VirtualClock:
    def __init__(self, start_ns: int = 10_000_000_000):
        self.t = start_ns

    def now_ns(self) -> int:
        return self.t

    def sleep(self, s: float) -> None:
        if s > 0:
            self.t += int(s * 1e9)

    def sleep_until(self, t_ns: int) -> None:
        if t_ns > self.t:
            self.t = t_ns


@dataclass
class KeyModel:
    u_floor: float
    u_sat: float
    top_db: float
    range_db: float
    d_hard: float
    d_soft: float
    lsat_ms: float
    repeat_ms: float
    hold_pwm: int
    decay_db_s: float
    dead: bool = False

    def outcome(self, u: float) -> Optional[Tuple[float, float]]:
        """(level dB, delay ms) for drive u, or None when it does not sound."""
        if self.dead or u < self.u_floor:
            return None
        s = min(1.0, (u - self.u_floor) / (self.u_sat - self.u_floor))
        return (self.top_db - self.range_db * (1 - s) ** 1.5,
                self.d_hard + (self.d_soft - self.d_hard) * (1 - s) ** 2)

    def pwm_floor(self) -> float:
        return self.u_floor * PWM_FULL


@dataclass
class Note:
    key: int
    onset_ns: int
    level_db: float
    damper_ns: Optional[int]       # when the damper lands (None: rings on)
    end_ns: Optional[int] = None   # cut short by a re-strike


@dataclass
class Episode:
    """One energize of one key, from first write to release."""
    key: int
    writes: List[Tuple[int, int]] = field(default_factory=list)   # (t_ns, pwm)
    max_on_together: int = 1


class FakePiano:
    def __init__(self, seed: int = 1, dead_keys=(95,), missing_boards=(),
                 i2c_rise_after: Optional[int] = None, compproto: bool = True,
                 uncalibrated=range(100, 108)):
        rng = random.Random(seed)
        self.models: Dict[int, KeyModel] = {}
        for m in range(24, 108):
            u_floor = rng.uniform(0.28, 0.42) + (0.05 if m < 48 else 0.0)
            self.models[m] = KeyModel(
                u_floor=u_floor,
                u_sat=min(0.97, u_floor + rng.uniform(0.35, 0.45)),
                top_db=rng.uniform(-22, -16),
                range_db=rng.uniform(22, 32),
                d_hard=rng.uniform(17, 25),
                d_soft=0.0,
                lsat_ms=rng.uniform(40, 55),
                repeat_ms=rng.uniform(25, 50),
                hold_pwm=int(rng.uniform(600, 1300)),
                decay_db_s=5.0 + (m - 24) * 0.25,
                dead=m in dead_keys,
            )
            self.models[m].d_soft = self.models[m].d_hard + rng.uniform(25, 45)
        self.missing_boards = set(missing_boards)
        self.i2c_rise_after = i2c_rise_after
        self.rng = random.Random(seed + 1)
        self.on: Dict[int, Episode] = {}
        self.last_release: Dict[int, int] = {}
        self.notes: List[Note] = []
        self.episodes: List[Episode] = []      # finished ones, for the selftest
        self.log: List[Tuple[int, str]] = []   # every line received
        self.i2cfails = 0
        self.trips = 0
        self.max_together = 0
        self.rawnote_count = 0
        # 2.1.7: a tablet-calibrated steptable row per key (4 rising PWMs from
        # just above the floor to full loudness), none on `uncalibrated`.
        self.compproto = compproto
        self.steptable: Dict[int, List[int]] = {}
        for m, km in self.models.items():
            if m in uncalibrated:
                continue
            lo, hi = km.pwm_floor() + 80, min(4095, km.u_sat * PWM_FULL)
            self.steptable[m] = [int(round((lo + (hi - lo) * i / 3) / 10) * 10) for i in range(4)]
        self.stepdelay: Dict[int, List[int]] = {}
        self.saved: Optional[Dict[int, List[int]]] = None

    # ---- the console ----------------------------------------------------
    def board_ok(self, key: int) -> bool:
        return 24 <= key <= 107 and (key - 24) // 12 not in self.missing_boards

    def handle(self, t: int, line: str) -> List[str]:
        self.log.append((t, line))
        out = [f"> {line}"]
        if line == "off":
            for k in list(self.on):
                self._release(t, k)
            out.append("  all keys released (per-board + ALLCALL)")
        elif line == "dump":
            for k, v in self._rows().items():
                out.append(f"{k}={v}")
            out.append("end")
        elif line.startswith("get "):
            name = line[4:].lstrip("!")
            rows = self._rows()
            for k, v in rows.items():
                if k.lstrip("!") == name:
                    out.append(f"{k}={v}")
                    break
            else:
                out.append("  unknown setting")
        elif line == "save":
            self.saved = {k: list(v) for k, v in self.stepdelay.items()}
            out.append("[settings] saved to NVS")
        elif re.match(r"steptable \d+$", line):
            k = int(line.split()[1])
            row = self.steptable.get(k)
            out.append(f"  steptable {k}: " + (" ".join(map(str, row)) if row else "not calibrated"))
        elif re.match(r"stepdelay \d+( \d+)*$", line):
            parts = [int(x) for x in line.split()[1:]]
            k, ds = parts[0], parts[1:]
            if not ds:
                d = self.stepdelay.get(k)
                out.append(f"  stepdelay {k}: " + (" ".join(map(str, d)) if d else "none"))
            elif any(x > 250 for x in ds) or len(ds) > 8:
                out.append("  usage: stepdelay <note> [d1..dN 0..250, one per step | clear] | stepdelay clear")
            elif len(ds) != len(self.steptable.get(k, [])):
                out.append(f"  stepdelay refused: key {k} has no steptable row of that length")
            else:
                self.stepdelay[k] = ds
                out.append(f"  stepdelay {k} = {len(ds)} delays (saved by save or the auto-save)")
        elif line.startswith("rawnote "):
            m = re.match(r"rawnote (\d+) (\d+)$", line)
            k, pwm = int(m.group(1)), min(int(m.group(2)), PWM_FULL)
            ok = self.board_ok(k)
            if ok:
                self._write(t, k, pwm)
            out.append(f"  rawnote {k} pwm={pwm} → {'OK' if ok else 'no board for note'}")
        else:
            out.append("  unknown command — type 'help'")
        return out

    def _rows(self) -> Dict[str, str]:
        boards = ",".join("MISSING" if i in self.missing_boards else "OK" for i in range(7))
        rows = {"!proto": "1", "!fw": "2.1.6-sim", "!ota": "confirmed", "!boards": boards,
                "!i2cfails": str(self.i2cfails), "!trips": str(self.trips),
                "!active": str(len(self.on)), "fullpower": "1", "hold": "2000",
                "min": "1200", "max": "4095", "freq": "1000"}
        if self.compproto:
            rows.update({"!compproto": "1", "!strikelag": "0", "!delaykeys": str(len(self.stepdelay)),
                         "strikecomp": "0", "holdpwm": "0", "holdafter": "80"})
        return rows

    # ---- the keys -------------------------------------------------------
    def _write(self, t: int, k: int, pwm: int) -> None:
        self.rawnote_count += 1
        if self.i2c_rise_after is not None and self.rawnote_count == self.i2c_rise_after:
            self.i2cfails += 1
        if pwm == 0:
            if k in self.on:
                self._release(t, k)
            return
        ep = self.on.get(k)
        if ep is None:
            ep = Episode(k)
            self.on[k] = ep
        ep.writes.append((t, pwm))
        n = len(self.on)
        self.max_together = max(self.max_together, n)
        for e in self.on.values():
            e.max_on_together = max(e.max_on_together, n)

    def _release(self, t: int, k: int) -> None:
        ep = self.on.pop(k)
        ep.writes.append((t, 0))
        self.episodes.append(ep)
        self._sound(ep)
        self.last_release[k] = t

    def _sound(self, ep: Episode) -> None:
        model = self.models[ep.key]
        t0, pwm0 = ep.writes[0]
        # The first drive level and how long it lasted decide the strike.
        first_len_ms = (ep.writes[1][0] - t0) / 1e6
        sag = 1.0 - 0.025 * (ep.max_on_together - 1)
        heat = sum((e.writes[-1][0] - e.writes[0][0]) / 1e6 for e in self.episodes[-80:]
                   if e.key == ep.key and t0 - e.writes[0][0] < 60e9)
        warm = 1.0 - 0.02 * min(1.0, heat / 6000.0)
        u = pwm0 / PWM_FULL * min(1.0, first_len_ms / model.lsat_ms) ** 0.8 * sag * warm
        # Repetition: too soon after the last release, the action has not reset.
        prev = self._prev_release(ep.key, t0)
        penalty = 0.0
        if prev is not None:
            gap = (t0 - prev) / 1e6
            if gap < model.repeat_ms * 0.45:
                return
            if gap < model.repeat_ms:
                penalty = (model.repeat_ms - gap) * 0.45
        res = model.outcome(u)
        if res is None:
            return
        level, delay = res
        level += self.rng.gauss(0, 0.4) - penalty
        delay += self.rng.gauss(0, 0.8)
        onset = t0 + int(delay * 1e6)
        # When does the key come up? At the first write below the hold PWM
        # after the strike phase (or the release).
        up_ns = ep.writes[-1][0]
        for tw, pw in ep.writes[1:]:
            if pw < model.hold_pwm:
                up_ns = tw
                break
        if pwm0 < model.hold_pwm:
            up_ns = max(onset, t0 + int(first_len_ms * 1e6))
        damper = None if ep.key >= 89 else max(up_ns, onset) + int(30e6)
        for n in self.notes[-40:]:
            if n.key == ep.key and n.end_ns is None and n.onset_ns < onset:
                n.end_ns = onset
        self.notes.append(Note(ep.key, onset, level, damper))

    def _prev_release(self, k: int, before: int) -> Optional[int]:
        best = None
        for e in self.episodes[:-1][-40:]:
            if e.key == k and e.writes[-1][0] <= before:
                best = e.writes[-1][0]
        return best


class FakeLink:
    """Byte pipe to the FakePiano, on the virtual clock."""

    def __init__(self, piano: FakePiano, clock: VirtualClock):
        self.piano = piano
        self.clock = clock
        self.q: List[Tuple[int, str]] = []

    def write(self, line: str) -> int:
        self.clock.t += 150_000          # 0.15 ms per write, like USB CDC
        t = self.clock.now_ns()
        for reply in self.piano.handle(t, line):
            self.q.append((t + 300_000, reply))
        return t

    def get(self, timeout: float) -> Optional[Tuple[int, str]]:
        if self.q:
            item = self.q.pop(0)
            self.clock.sleep_until(item[0])
            return item
        self.clock.sleep(timeout)
        return None

    def close(self) -> None:
        pass


class FakeAudio:
    """Synthesizes the microphone signal for any time window, on demand."""

    MUSIC_CHUNK_S = 2.0

    def __init__(self, piano: FakePiano, clock: VirtualClock, seed: int = 1, fs: int = FS):
        self.piano = piano
        self.clock = clock
        self.seed = seed
        self.fs = fs
        self.keep: Optional[str] = None
        self.first_ns = clock.now_ns()

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def segment(self, t0_ns: int, t1_ns: int) -> np.ndarray:
        self.clock.sleep_until(t1_ns + 20_000_000)   # as if waiting for the audio to arrive
        n = int((t1_ns - t0_ns) * self.fs / 1e9)
        t = t0_ns / 1e9 + np.arange(n) / self.fs
        x = self._background(t0_ns, n, t)
        for note in self.piano.notes[-200:]:
            self._add_note(x, t, note)
        return x.astype(np.float32)

    def _background(self, t0_ns: int, n: int, t: np.ndarray) -> np.ndarray:
        rng = np.random.default_rng([self.seed, t0_ns // 1000])
        x = rng.normal(0.0, 0.003, n)                  # room noise, about -50 dBFS
        c0 = int(t[0] // self.MUSIC_CHUNK_S)
        c1 = int(t[-1] // self.MUSIC_CHUNK_S) if n else c0
        for c in range(c0, c1 + 1):
            r = random.Random(self.seed * 1_000_003 + c)
            if r.random() > 0.35:
                continue                               # no music in this chunk
            a, b = c * self.MUSIC_CHUNK_S, (c + 1) * self.MUSIC_CHUNK_S
            sel = (t >= a) & (t < b)
            if not sel.any():
                continue
            tt = t[sel]
            fade = np.clip(np.minimum(tt - a, b - tt) / 0.05, 0, 1)
            for _ in range(3):
                f = f0(r.randint(40, 90))
                amp = 10 ** (r.uniform(-40, -30) / 20)
                x[sel] += amp * fade * np.sin(2 * np.pi * f * tt) * (0.6 + 0.4 * np.sin(2 * np.pi * 3 * tt))
        return x

    def _add_note(self, x: np.ndarray, t: np.ndarray, note: Note) -> None:
        on = note.onset_ns / 1e9
        if on > t[-1] + 0.001:
            return
        # long gone before this window: skip the arithmetic
        if note.end_ns is not None and note.end_ns / 1e9 < t[0] - 0.05:
            return
        if note.damper_ns is not None and note.damper_ns / 1e9 < t[0] - 1.5:
            return
        if t[0] - on > 15.0:
            return
        rel = t - on
        model = self.piano.models[note.key]
        env = np.where(rel < 0, 0.0, np.minimum(rel / 0.002, 1.0))
        decay_db = model.decay_db_s * np.maximum(rel, 0)
        if note.damper_ns is not None:
            after = np.maximum(t - note.damper_ns / 1e9, 0)
            decay_db = decay_db + 90.0 * after
        if note.end_ns is not None:
            decay_db = decay_db + np.where(t > note.end_ns / 1e9, 200.0, 0.0)
        env = env * 10 ** (-decay_db / 20)
        if env.max() < 1e-6:
            return
        amp = 10 ** (note.level_db / 20)
        weights = [0.15 if note.key < 48 else 1.0, 0.7, 0.5, 0.35, 0.2, 0.1]
        if note.key < 48:
            # the band sums harmonics 2..4; scale so the band level matches level_db
            norm = math.sqrt(sum(w * w for w in weights[1:4]) / 2.0)
        else:
            norm = math.sqrt(sum(w * w for w in weights[0:2]) / 2.0)
        f = f0(note.key)
        sig = np.zeros_like(t)
        for h, w in enumerate(weights, start=1):
            if h * f < self.fs / 2:
                sig += w * np.sin(2 * np.pi * h * f * rel)
        # the hammer's click: 3 ms of broadband noise
        click_sel = (rel >= 0) & (rel < 0.003)
        if click_sel.any():
            rng = np.random.default_rng([self.seed, note.onset_ns // 1000])
            sig[click_sel] += 0.5 * rng.normal(0, 1, int(click_sel.sum()))
        x += amp / norm * env * sig

    # --keep-audio in simulation: synthesize the whole session afterwards.
    def save_wav(self, path: str, t_end_ns: int) -> None:
        import wave
        with wave.open(path, "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(self.fs)
            t = self.first_ns
            step = int(2e9)
            while t < t_end_ns:
                n = int(min(step, t_end_ns - t) * self.fs / 1e9)
                tt = t / 1e9 + np.arange(n) / self.fs
                x = self._background(t, n, tt)
                for note in self.piano.notes:
                    if note.onset_ns / 1e9 < tt[-1] and note.onset_ns / 1e9 > tt[0] - 12:
                        self._add_note(x, tt, note)
                w.writeframes((np.clip(x, -1, 1) * 32767).astype("<i2").tobytes())
                t += step
