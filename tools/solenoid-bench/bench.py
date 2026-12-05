#!/usr/bin/env python3
# ============================================================================
#  Player Piano - ESP32-S3 self-playing acoustic piano
#  Copyright (c) 2026 Steven Jin <stevenjin20090101@gmail.com>
#  Original author & creator: Steven Jin.
#  Licensed under the MIT License (see LICENSE). This copyright and attribution
#  notice MUST be preserved in all copies or substantial portions of the work.
#  Authorship provenance (Ed25519 fingerprint): eab16a502f679465  - see PROVENANCE.md
# ============================================================================
# Solenoid bench: measure what the piano's solenoids can really do - loudness
# against force, strike delay, repeatability, pulse-length control,
# repetition, hold force, chord sag and (optionally) heat drift - with a USB
# cable to the controller and the Mac's microphone. See README.md.
#
#   .venv/bin/python bench.py --quick            # about 19 minutes: 12 keys, TS on all 84
#   .venv/bin/python bench.py --full             # T1/T2 and TS on all 84 keys
#   .venv/bin/python bench.py --write-delays results/<run>/delays.json   # stepdelay rows; no strike
#   .venv/bin/python bench.py --simulate         # no piano: the built-in fake
#   .venv/bin/python bench.py --selftest         # check the analysis on the fake
#
# Safety: safety.py. Only Energizer.energize() drives a coil.

from __future__ import annotations

import argparse
import datetime as dt
import glob
import json
import os
import sys
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

import analysis as an
from analysis import Envelopes, analyze_strike, analyze_second_strike, median, linfit
from piano_console import BenchStop, Console, RealClock, SerialLink
from safety import CounterGuard, Energizer, ExitGuard, PWM_FULL

HERE = os.path.dirname(os.path.abspath(__file__))

QUICK_KEYS = [24, 31, 38, 45, 52, 60, 67, 74, 81, 88, 95, 103]
ALL_KEYS = list(range(24, 108))
UNDAMPED_FROM = 89                   # keys 89 and up have no dampers
STRIKE_MS = 100
POST_MS = 450                        # audio analysed after each command
T1_COARSE = [700, 900, 1100, 1300, 1500, 1750, 2000, 2400, 2800, 3400, 4096]
T4_LENGTHS = [6, 8, 10, 12, 15, 20, 25, 30, 40, 55, 75, 100]
T5_GAPS = [120, 90, 70, 50, 40, 30, 25, 20, 15]
T5_STRIKE_MS = 60
T7_HOLDS = [3000, 2400, 2000, 1700, 1400, 1200, 1000, 850, 700, 575, 450]
T7_STRIKE_MS, T7_TOTAL_MS = 40, 700
T8_SIZES = [2, 4, 6, 8, 10]
T9_STRIKES, T9_PERIOD_MS = 60, 400
DEFAULT_MID_PWM = 2400
COUNTER_EVERY = 20                   # also read the counters every 20 measurements
ALL_TESTS = ["T1", "T2", "TS", "T3", "T4", "T5", "T7", "T8", "T9"]
DEFAULT_TESTS = ["T1", "T2", "TS", "T3", "T4", "T5", "T7", "T8"]
TS_SPREAD_MS = 8.0                   # two delays further apart than this: a third strike
TS_FLAG_MS = 10.0                    # raw delays rising with PWM by more than this: flagged
TS_MAX_MS = 250                      # the firmware's stepdelay range is 0..250


def register(k: int) -> str:
    return "bass" if k < 48 else ("middle" if k < 72 else "treble")


def board_keys(i: int) -> range:
    return range(24 + 12 * i, 36 + 12 * i)


class Bench:
    def __init__(self, console: Console, energizer: Energizer, counters: CounterGuard,
                 audio, clock, out_dir: str, say: Callable[[str], None] = print):
        self.console = console
        self.en = energizer
        self.counters = counters
        self.audio = audio
        self.clock = clock
        self.out_dir = out_dir
        self.say = say
        self.raw = open(os.path.join(out_dir, "raw.jsonl"), "w")
        self.results: Dict = {"T0": {}, "T1": {}, "TS": {}, "T3": {}, "T4": {}, "T5": {}, "T7": {},
                              "T8": {}, "T9": {}}
        self.max_delay: Optional[Dict] = None    # the largest clean strike delay, for holdafter
        self.findings: List[str] = []
        self.skipped: Dict[int, str] = {}
        self.silent_top: Dict[int, int] = {}
        self.quietest: Dict[int, float] = {}     # lowest baseline seen per key: its quiet-room floor
        self.t_start_ns = clock.now_ns()
        self.stopped: Optional[str] = None
        self.ref_key = 60
        self.n_measured = 0

    # ---- bookkeeping ----------------------------------------------------
    def write_raw(self, rec: Dict) -> None:
        self.raw.write(json.dumps(rec) + "\n")
        self.raw.flush()

    def usable(self, k: int) -> bool:
        return k not in self.en.dead and k not in self.en.missing

    def wait_quiet(self, k: int) -> None:
        """Before a strike, wait for the key's band to settle near its quiet
        floor, so the baseline is the room and not a ringing tail (its own
        last strike, a neighbour's). Keys 89 and up have no dampers and ring
        on: up to 6 s for them, 1.5 s for the others."""
        if k not in self.quietest:
            return
        limit = 6.0 if k >= UNDAMPED_FROM else 1.5
        waited = 0.0
        while True:
            now = self.clock.now_ns()
            seg = self.audio.segment(now - 400_000_000, now)
            env = an.band_envelope(seg, k, "narrow")
            level = float(10 * np.log10(np.mean(10 ** (env[-250:-30] / 10))))
            if level <= self.quietest[k] + an.UNSTABLE_SPREAD_DB or waited >= limit:
                return
            self.clock.sleep(0.1)
            waited += 0.1

    def steady(self, key: int, res: Dict) -> None:
        """A baseline is unsteady only when something extra is in the key's band:
        it sits more than 6 dB over the quietest baseline this key has had and
        either its 50 ms blocks spread more than 6 dB or the strike did not
        rise above it. (A quiet narrow band always flickers by a few dB; that
        alone is no reason to retry.)"""
        q = min(self.quietest.get(key, res["baseline_db"]), res["baseline_db"])
        self.quietest[key] = q
        quiet = res["baseline_db"] <= q + an.UNSTABLE_SPREAD_DB
        steady = res["baseline_spread_db"] <= an.UNSTABLE_SPREAD_DB
        # A steady but loud baseline (a held tone in the band) is fine for a
        # strike that rose above it, but a miss under it proves nothing.
        res["stable"] = bool(quiet or (steady and res["sounded"]))

    @staticmethod
    def combine(attempts: List[Dict]) -> Dict:
        """Up to three attempts: the first with a steady baseline wins;
        if none was steady, the median of all of them, marked low confidence."""
        for a in attempts:
            if a.get("stable"):
                out = dict(a)
                out["confidence"] = "ok" if len(attempts) == 1 else "retried"
                out["attempts"] = len(attempts)
                return out
        sounded = sum(bool(a["sounded"]) for a in attempts) * 2 > len(attempts)
        agree = [a for a in attempts if bool(a["sounded"]) == sounded]   # the majority's numbers
        out = dict(agree[-1])
        for key, val in agree[-1].items():
            vals = [a.get(key) for a in agree]
            if isinstance(val, bool):
                out[key] = sum(bool(v) for v in vals) * 2 > len(vals)
            elif isinstance(val, (int, float)) and key not in ("key", "t_cmd_ns", "attempt"):
                out[key] = median(vals)
        out["confidence"] = "low"
        out["attempts"] = len(attempts)
        return out

    def measure(self, test: str, key: int, segments: Sequence[Tuple[int, int]], meta: Dict,
                post_ms: float = POST_MS,
                analyzer: Optional[Callable] = None) -> Optional[Dict]:
        """Strike one key, analyse it, retry (up to 3) on an unsteady baseline."""
        if not self.usable(key):
            return None
        self.n_measured += 1
        if self.n_measured % COUNTER_EVERY == 0:      # rule 4, also inside long blocks
            self.counters.check(f"during {test}")
        self.wait_quiet(key)
        attempts = []
        for attempt in range(3):
            strike = self.en.energize([key], segments)
            if key in self.en.missing:
                self.skipped[key] = "the piano says no board for this key"
                return None
            t0 = strike.t_cmd_ns - int(an.PRE_MS * 1e6)
            seg = self.audio.segment(t0, strike.t_cmd_ns + int(post_ms * 1e6))
            env = Envelopes(seg, t0, strike.t_cmd_ns, key)
            res = analyzer(env, strike) if analyzer else analyze_strike(env)
            self.steady(key, res)
            rec = {"test": test, "key": key, "attempt": attempt + 1, "segments": list(segments),
                   **meta, "t_cmd_ns": strike.t_cmd_ns, "on_ms": strike.on_ms,
                   "achieved_on_ms": strike.achieved_on_ms, **res}
            self.write_raw(rec)
            attempts.append(rec)
            if res["stable"]:
                break
        result = self.combine(attempts)
        if result["sounded"] and result.get("onset_ms") is not None and result["confidence"] != "low":
            if self.max_delay is None or result["onset_ms"] > self.max_delay["ms"]:
                self.max_delay = {"ms": result["onset_ms"], "test": test, "key": key,
                                  "pwm": segments[0][0], "length_ms": segments[0][1]}
        # Rule 5: no sound at the top PWM three times in a row -> dead.
        if len(segments) == 1 and segments[0][0] == PWM_FULL and segments[0][1] >= 60:
            if result["sounded"]:
                self.silent_top[key] = 0
            else:
                self.silent_top[key] = self.silent_top.get(key, 0) + 1
                if self.silent_top[key] >= 3:
                    self.en.dead.add(key)
                    self.skipped[key] = "dead: no sound at full force three times in a row"
                    self.findings.append(f"Key {key} made no sound at full force three times in a "
                                         "row; marked dead and not struck again.")
                    self.say(f"  key {key}: no sound at full force three times - marked dead")
        return result

    # ---- T0 preflight ---------------------------------------------------
    def t0(self, info: Dict) -> None:
        r = self.results["T0"]
        r.update(info)
        self.counters.check("T0 start")
        r["counters_start"] = {"i2cfails": self.counters.last[0], "trips": self.counters.last[1]}
        self.say("T0 preflight: listening to the room for 2 s...")
        now = self.clock.now_ns()
        noise = self.audio.segment(now, now + 2_000_000_000)
        r["room_noise_dbfs"] = round(an.rms_dbfs(noise), 1)
        if not np.any(noise):
            raise BenchStop("the microphone delivers pure silence: check that this app may use "
                            "the microphone (System Settings > Privacy & Security > Microphone)")
        self.say(f"  room noise {r['room_noise_dbfs']} dBFS")
        candidates = [60, 59, 62, 57, 64, 55, 65, 67, 53, 69, 52, 71]
        ref = next((k for k in candidates if self.usable(k)), None)
        if ref is None:
            raise BenchStop("no usable key near middle C for the preflight check")
        self.ref_key = ref
        res = None
        for _ in range(2):
            res = self.measure("T0", ref, [(PWM_FULL, STRIKE_MS)], {"pwm": PWM_FULL})
            if res and res["sounded"] and res["rise_db"] >= 20:
                break
        r["ref_key"] = ref
        r["ref_rise_db"] = res["rise_db"] if res else None
        if not res or not res["sounded"] or (res["rise_db"] or 0) < 20:
            raise BenchStop(f"the microphone can't hear the piano: key {ref} at full force rose "
                            f"{res['rise_db'] if res else '?'} dB over the room (20 dB needed). "
                            "Move the microphone closer to the strings.")
        self.say(f"  key {ref} at full force: {res['rise_db']:.0f} dB over the room - good")
        self.counters.check("T0 end")

    # ---- T1/T2 loudness and delay against PWM ----------------------------
    def t1(self, keys: List[int]) -> None:
        self.say(f"T1 loudness against force: {len(keys)} keys")
        pts: Dict[int, List[Dict]] = {k: [] for k in keys}

        def strike(k, pwm, phase):
            res = self.measure("T1", k, [(pwm, STRIKE_MS)], {"pwm": pwm, "phase": phase})
            if res:
                pts[k].append({"pwm": pwm, "sounded": res["sounded"], "level_db": res["level_db"],
                               "rise_db": res["rise_db"],
                               # a noisy baseline delays the timing band's crossing: no delay from it
                               "onset_ms": res["onset_ms"] if res["confidence"] != "low" else None,
                               "confidence": res["confidence"]})

        for pwm in T1_COARSE:
            for k in keys:
                strike(k, pwm, "coarse")
        # A key silent at full: two more tries at full (rule 5 marks it dead).
        for k in keys:
            while self.usable(k) and not any(p["sounded"] for p in pts[k] if p["pwm"] == PWM_FULL):
                strike(k, PWM_FULL, "recheck")
        # Fine levels around where each key first sounds, twice each.
        fine: Dict[int, List[int]] = {}
        for k in keys:
            if not self.usable(k):
                continue
            # The lowest coarse level from which every level above sounded (a
            # miss under a noisy baseline does not count against it).
            hi = None
            for pwm in reversed(T1_COARSE):
                at = [p for p in pts[k] if p["pwm"] == pwm]
                if any(not p["sounded"] and p["confidence"] != "low" for p in at):
                    break
                if any(p["sounded"] for p in at):
                    hi = pwm
            if hi is None:
                continue
            # ...and the highest level under it that surely stayed silent.
            below = [pwm for pwm in T1_COARSE if pwm < hi and any(
                not p["sounded"] and p["confidence"] != "low" for p in pts[k] if p["pwm"] == pwm)]
            lo = below[-1] if below else max(200, hi - 300)
            step = (hi - lo) / 5.0
            fine[k] = [int(round(lo + step * i)) for i in range(1, 5)] + [hi]
        for _rep in range(2):
            for i in range(5):
                for k in keys:
                    if k in fine and self.usable(k):
                        strike(k, fine[k][i], "fine")
        for k in keys:
            if pts[k]:
                self.results["T1"][k] = summarize_t1(pts[k])
                s = self.results["T1"][k]
                if s.get("floor") is not None:
                    self.say(f"  key {k}: floor {s['floor']}, top {s['top']}, range {s['range_db']} dB, "
                             f"delay {s['delay_floor_ms']} -> {s['delay_top_ms']} ms")
                else:
                    self.say(f"  key {k}: never sounded")

    def floor_top(self, k: int) -> Tuple[Optional[int], Optional[int]]:
        s = self.results["T1"].get(k) or {}
        return s.get("floor"), s.get("top")

    # ---- TS strike delay at each calibrated step ---------------------------
    def ts(self, keys: List[int]) -> None:
        """The delay from command to sound at each PWM of each key's steptable
        row, for the firmware's `stepdelay` rows (2.1.7). Writes delays.json."""
        rows: Dict[int, List[int]] = {}
        unusable = {k: self.skipped.get(k, "not usable") for k in keys if not self.usable(k)}
        for k in keys:
            if not self.usable(k):
                continue
            row = self.console.steptable(k)
            if row is None:
                raise BenchStop(f"the piano did not answer `steptable {k}`")
            if len(row) >= 2:
                rows[k] = row
        r = self.results["TS"]
        r["uncalibrated"] = [k for k in keys if self.usable(k) and k not in rows]
        if not rows:
            msg = ("TS skipped: no key has a steptable row. Calibrate the loudness steps on the tablet "
                   "first, then run the bench again to measure the strike delays.")
            self.findings.append(msg)
            self.say(msg)
            return
        self.say(f"TS strike delay at each calibrated step: {len(rows)} keys")
        got: Dict[Tuple[int, int], List[float]] = {(k, i): [] for k in rows for i in range(len(rows[k]))}
        heard: Dict[Tuple[int, int], int] = {key: 0 for key in got}
        order = strike_order(sorted(rows))
        steps = max(len(v) for v in rows.values())

        def strike(k: int, i: int) -> None:
            res = self.measure("TS", k, [(rows[k][i], STRIKE_MS)], {"pwm": rows[k][i], "step": i + 1})
            if res and res["sounded"]:
                heard[(k, i)] += 1
                if res["onset_ms"] is not None and res["confidence"] != "low":
                    got[(k, i)].append(res["onset_ms"])

        for _rep in range(2):
            for i in range(steps):
                for k in order:
                    if i < len(rows[k]) and self.usable(k):
                        strike(k, i)
        # More strikes where the two disagree or one gave no clean time: until
        # the median rests on three (or two that agree), at most 5 strikes.
        tries: Dict[Tuple[int, int], int] = {key: 2 for key in got}
        for _round in range(3):
            for i in range(steps):
                for k in order:
                    if i < len(rows[k]) and self.usable(k):
                        ds = got[(k, i)]
                        settled = len(ds) >= 3 or (len(ds) == 2 and abs(ds[0] - ds[1]) <= TS_SPREAD_MS)
                        if not settled and tries[(k, i)] < 5 and (ds or heard[(k, i)]):
                            tries[(k, i)] += 1
                            strike(k, i)
        keys_out: Dict[int, Dict] = {}
        no_row: Dict[int, str] = dict(unusable)
        for k in sorted(rows):
            if not self.usable(k):
                no_row[k] = self.skipped.get(k, "not usable")
                continue
            bad = [i for i in range(len(rows[k])) if not got[(k, i)]]
            if bad:
                i = bad[0]
                no_row[k] = (f"step {i + 1} (PWM {rows[k][i]}) never sounded" if not heard[(k, i)]
                             else f"step {i + 1} (PWM {rows[k][i]}) gave no clean onset time")
                continue
            raw = [median(got[(k, i)]) for i in range(len(rows[k]))]
            fit = nonincreasing(raw)
            rise = max([raw[j] - raw[i] for i in range(len(raw)) for j in range(i + 1, len(raw))] + [0.0])
            keys_out[k] = {"pwms": rows[k], "raw_ms": [round(x, 1) for x in raw],
                           "fitted_ms": [round(x, 1) for x in fit],
                           "samples": [got[(k, i)] for i in range(len(rows[k]))],
                           "flagged": rise > TS_FLAG_MS, "worst_rise_ms": round(rise, 1)}
        if not keys_out:
            self.findings.append("TS: no key gave a delay at every step; no delays to write.")
        offset = min(min(v["fitted_ms"]) for v in keys_out.values()) if keys_out else 0.0
        for v in keys_out.values():
            v["delays"] = [int(min(TS_MAX_MS, max(0, round(x - offset)))) for x in v["fitted_ms"]]
        lag_raw = max((max(v["fitted_ms"]) for v in keys_out.values()), default=None)
        lag = max((max(v["delays"]) for v in keys_out.values()), default=None)
        flagged = [k for k, v in keys_out.items() if v["flagged"]]
        r.update({"keys": keys_out, "no_row": no_row, "offset_ms": round(offset, 1),
                  "lag_raw_ms": lag_raw, "lag_ms": lag, "flagged": flagged})
        for k, why in no_row.items():
            self.findings.append(f"TS: key {k} gets no stepdelay row: {why}.")
        if flagged:
            self.findings.append(f"TS: keys {flagged} were slower at a harder step by more than "
                                 f"{TS_FLAG_MS:.0f} ms (smoothed out; worth a listen).")
        if lag is not None and lag > 150:
            self.findings.append(f"TS: the spread of delays is {lag} ms; the firmware caps its lag at 150 ms, "
                                 "so the slowest notes will still sound a little late.")
        doc = {"made_by": "tools/solenoid-bench", "firmware": self.results["T0"].get("fw"),
               "note": "Delays in ms per steptable step, normalised so the smallest is 0. "
                       "Write them with: bench.py --write-delays <this file>",
               "offset_ms": round(offset, 1), "lag_raw_ms": lag_raw, "lag_ms": lag,
               "keys": {str(k): {"pwms": v["pwms"], "delays": v["delays"], "raw_ms": v["raw_ms"]}
                        for k, v in keys_out.items()},
               "flagged": flagged, "no_row": {str(k): v for k, v in no_row.items()},
               "uncalibrated": r["uncalibrated"]}
        with open(os.path.join(self.out_dir, "delays.json"), "w") as f:
            json.dump(doc, f, indent=1)
        self.say(f"  {len(keys_out)} keys measured, lag {lag} ms after removing {offset:.0f} ms common "
                 f"to all; {len(no_row)} without a row; delays.json written")

    # ---- T3 repeatability ------------------------------------------------
    def t3(self, keys: List[int]) -> None:
        self.say("T3 repeatability: 3 levels x 6 strikes")
        levels: Dict[int, List[Tuple[str, int]]] = {}
        for k in keys:
            fl, top = self.floor_top(k)
            if fl is None:
                continue
            just = min(top, fl + max(100, int(0.1 * (top - fl))))
            levels[k] = [("just above floor", just), ("middle", (fl + top) // 2), ("top", top)]
        got: Dict[int, Dict[str, List[Dict]]] = {k: {} for k in levels}
        for _rep in range(6):
            for i in range(3):
                for k in levels:
                    name, pwm = levels[k][i]
                    res = self.measure("T3", k, [(pwm, STRIKE_MS)], {"pwm": pwm, "level": name})
                    if res:
                        got[k].setdefault(name, []).append(res)
        for k, by in got.items():
            out = {}
            for name, pwm in levels[k]:
                rs = by.get(name, [])
                lv = [r["level_db"] for r in rs if r["sounded"] and r["level_db"] is not None]
                on = [r["onset_ms"] for r in rs if r["sounded"] and r["onset_ms"] is not None]
                out[name] = {"pwm": pwm, "n": len(rs), "sounded": len(lv),
                             "level_sd_db": round(float(np.std(lv)), 2) if len(lv) > 1 else None,
                             "level_span_db": round(max(lv) - min(lv), 2) if lv else None,
                             "onset_sd_ms": round(float(np.std(on)), 2) if len(on) > 1 else None,
                             "onset_span_ms": round(max(on) - min(on), 2) if on else None}
            self.results["T3"][k] = out
            self.say(f"  key {k}: " + ", ".join(
                f"{n} +-{v['level_sd_db']} dB / +-{v['onset_sd_ms']} ms" for n, v in out.items()))

    # ---- T4 pulse length at full on -------------------------------------
    def t4(self, keys: List[int]) -> None:
        self.say("T4 pulse-length control (full on, no PWM)")
        pts: Dict[int, List[Dict]] = {k: [] for k in keys}
        for _rep in range(2):
            for L in T4_LENGTHS:
                for k in keys:
                    res = self.measure("T4", k, [(PWM_FULL, L)], {"length_ms": L})
                    if res:
                        pts[k].append({"length_ms": L, "achieved_on_ms": res["achieved_on_ms"],
                                       "sounded": res["sounded"], "level_db": res["level_db"],
                                       "onset_ms": res["onset_ms"] if res["confidence"] != "low" else None,
                                       "confidence": res["confidence"]})
        for k in keys:
            if pts[k]:
                self.results["T4"][k] = summarize_t4(pts[k], self.results["T1"].get(k))
                s = self.results["T4"][k]
                self.say(f"  key {k}: shortest {s['shortest_ms']} ms, range {s['range_db']} dB "
                         f"(PWM range {s['pwm_range_db']} dB)")

    # ---- T5 repetition --------------------------------------------------
    def t5(self, keys: List[int]) -> None:
        self.say("T5 repetition: two 60 ms strikes, gap 120 -> 15 ms")

        # The reference: each key's lone 60 ms strike, twice; its tail is what
        # "no second strike" looks like.
        refs: Dict[int, List[np.ndarray]] = {k: [] for k in keys}
        ref_ms = 2 * T5_STRIKE_MS + max(T5_GAPS) + 300

        def keep_ref(env, s):
            r = analyze_strike(env)
            refs[s.keys[0]].append(an.envelope_from_command(env, ref_ms))
            return r

        for _rep in range(2):
            for k in keys:
                self.measure("T5", k, [(PWM_FULL, T5_STRIKE_MS)], {"kind": "reference"},
                             post_ms=ref_ms + 20, analyzer=keep_ref)
        ref_env = {k: np.median(np.array(v), axis=0) for k, v in refs.items()
                   if v and k < UNDAMPED_FROM}

        def analyzer(env, s):
            t2 = (s.t_seg_ns[2] - s.t_cmd_ns) / 1e6
            r = analyze_strike(env, search_ms=t2, peak_end_ms=t2 + 10.0)
            r.update(analyze_second_strike(env, t2, r["onset_ms"] or r.get("onset_coarse_ms"),
                                           r["level_db"] if r["sounded"] else None,
                                           r["baseline_db"], ref_env.get(s.keys[0])))
            r["gap_achieved_ms"] = round((s.t_seg_ns[2] - s.t_seg_ns[1]) / 1e6, 2)
            return r

        pts: Dict[int, List[Dict]] = {k: [] for k in keys}
        for gap in T5_GAPS:
            for k in keys:
                segs = [(PWM_FULL, T5_STRIKE_MS), (0, gap), (PWM_FULL, T5_STRIKE_MS)]
                res = self.measure("T5", k, segs, {"gap_ms": gap},
                                   post_ms=2 * T5_STRIKE_MS + gap + 300, analyzer=analyzer)
                if res:
                    ok = bool(res["sounded"] and res["sounded2"] and res["drop_db"] is not None
                              and res["drop_db"] <= 3.0)
                    pts[k].append({"gap_ms": gap, "gap_achieved_ms": res["gap_achieved_ms"],
                                   "ok": ok, "low_confidence": res["confidence"] == "low", "drop_db": res["drop_db"], "sounded2": res["sounded2"],
                                   "excess2_db": res.get("excess2_db")})
        for k in keys:
            if pts[k]:
                fastest = lowest_consistent([(p["gap_ms"], p["ok"]) for p in pts[k]
                                             if p["ok"] or not p["low_confidence"]])
                self.results["T5"][k] = {"points": pts[k], "fastest_gap_ms": fastest,
                                         # Without a damper the first note rings on through the
                                         # second strike, so the two are hard to tell apart.
                                         "undamped": k >= UNDAMPED_FROM,
                                         "repeats_per_s": round(1000.0 / (T5_STRIKE_MS + fastest), 1)
                                         if fastest is not None else None}
                self.say(f"  key {k}: smallest clean gap {fastest} ms")

    # ---- T7 hold force ---------------------------------------------------
    def t7(self, keys: List[int]) -> None:
        keys = [k for k in keys if k < UNDAMPED_FROM]
        if self.en.max_on_ms < T7_TOTAL_MS:
            self.findings.append("T7 skipped: the piano's hold watchdog is set too short for a 700 ms hold.")
            return
        self.say(f"T7 hold force: {len(keys)} damped keys")

        def analyzer(env, s):
            r = analyze_strike(env)
            r["level600_db"] = round(env.mean_db(env.narrow, 580.0, 620.0), 2)
            # The decay: level at 600 ms against the strike's own peak, so a
            # slightly louder or softer strike does not look like a hold change.
            r["decay600_db"] = (round(r["level600_db"] - r["level_db"], 2)
                                if r["sounded"] and r["level_db"] is not None else None)
            return r

        # The full-hold reference is the same 40 ms strike, held at full.
        plan = [("full", [(PWM_FULL, T7_STRIKE_MS), (PWM_FULL, T7_TOTAL_MS - T7_STRIKE_MS)]),
                ("note100", [(PWM_FULL, STRIKE_MS)])] * 2
        plan += [(h, [(PWM_FULL, T7_STRIKE_MS), (h, T7_TOTAL_MS - T7_STRIKE_MS)]) for h in T7_HOLDS]
        got: Dict[int, List[Tuple]] = {k: [] for k in keys}
        for name, segs in plan:
            for k in keys:
                res = self.measure("T7", k, segs, {"hold": name}, post_ms=650, analyzer=analyzer)
                if res:
                    got[k].append((name, res["decay600_db"], res["confidence"] == "low"))
        for k in keys:
            full = median([v for n, v, _ in got[k] if n == "full"])
            n100 = median([v for n, v, _ in got[k] if n == "note100"])
            if full is None or n100 is None:
                continue
            sep = full - n100
            pts = []
            for h in T7_HOLDS:
                v, low = next(((v, lo) for n, v, lo in got[k] if n == h), (None, True))
                held = v is not None and abs(v - full) <= 3.0 and abs(v - full) < abs(v - n100)
                pts.append({"pwm": h, "decay600_db": v, "held": held, "low_confidence": low})
            lowest = lowest_consistent([(p["pwm"], p["held"]) for p in pts])
            self.results["T7"][k] = {"full_ref_decay_db": round(full, 2),
                                     "note100_ref_decay_db": round(n100, 2),
                                     "separation_db": round(sep, 2), "conclusive": sep >= 6.0,
                                     "points": pts, "lowest_hold_pwm": lowest if sep >= 6.0 else None}
            self.say(f"  key {k}: lowest PWM that holds the key down: "
                     f"{lowest if sep >= 6.0 else 'inconclusive'}")

    # ---- T8 chord sag ----------------------------------------------------
    def chord_notes(self) -> List[int]:
        """Ten neighbouring damped keys, 60..69 if healthy, else the nearest
        healthy run of ten. Neighbouring semitones keep their pitch bands
        apart (harmonic 2 of each lands outside the cluster)."""
        for start in [60, 59, 61, 58, 62, 57, 63, 56, 64, 55, 65, 54, 66, 53, 67, 52, 68, 51, 69, 50]:
            run = list(range(start, start + 10))
            if run[-1] < UNDAMPED_FROM and all(self.usable(k) for k in run):
                return run
        return []

    def t8(self) -> None:
        notes = self.chord_notes()
        if not notes:
            self.findings.append("T8 skipped: no run of ten healthy keys for the chords.")
            return
        mids = [(self.floor_top(k)[0] + self.floor_top(k)[1]) // 2 for k in notes
                if self.floor_top(k)[0] is not None]
        mid = int(median(mids)) if mids else DEFAULT_MID_PWM
        self.say(f"T8 chord sag: keys {notes[0]}..{notes[-1]} at PWM {mid} and full")
        solo: Dict[Tuple[int, int], List[float]] = {}
        for _rep in range(2):
            for pwm in (mid, PWM_FULL):
                for k in notes:
                    res = self.measure("T8", k, [(pwm, STRIKE_MS)], {"kind": "solo", "pwm": pwm})
                    if res and res["sounded"]:
                        solo.setdefault((k, pwm), []).append(res["level_db"])
        chords = []
        for _rep in range(2):
            for pwm in (mid, PWM_FULL):
                for n in T8_SIZES:
                    keys = [k for k in notes if self.usable(k)][:n]
                    if len(keys) < n:
                        continue
                    chords.append(self.chord(keys, pwm, solo))
        by: Dict[str, Dict[int, List[float]]] = {}
        for c in chords:
            lvl = "full" if c["pwm"] == PWM_FULL else "mid"
            by.setdefault(lvl, {}).setdefault(c["size"], []).extend(
                [d for d in c["sag_db"] if d is not None])
        self.results["T8"] = {
            "notes": notes, "mid_pwm": mid, "chords": chords,
            "solo_db": {f"{k}@{p}": round(median(v), 2) for (k, p), v in solo.items()},
            "mean_sag_db": {lvl: {n: round(float(np.mean(v)), 2) for n, v in sorted(d.items()) if v}
                            for lvl, d in by.items()},
        }
        for lvl, d in self.results["T8"]["mean_sag_db"].items():
            self.say(f"  {lvl}: " + ", ".join(f"{n} notes {v:+.1f} dB" for n, v in d.items()))

    def chord(self, keys: List[int], pwm: int, solo) -> Dict:
        attempts = []
        for attempt in range(3):
            with self.en.chord_mode():
                strike = self.en.energize(keys, [(pwm, STRIKE_MS)])
            t0 = strike.t_cmd_ns - int(an.PRE_MS * 1e6)
            seg = self.audio.segment(t0, strike.t_cmd_ns + int(POST_MS * 1e6))
            per = []
            for k in keys:
                r = analyze_strike(Envelopes(seg, t0, strike.t_cmd_ns, k))
                self.steady(k, r)
                r.update(key=k)
                per.append(r)
                self.write_raw({"test": "T8", "kind": "chord", "size": len(keys), "pwm": pwm,
                                "attempt": attempt + 1, "chord": keys, "t_cmd_ns": strike.t_cmd_ns,
                                "achieved_on_ms": strike.achieved_on_ms, **r})
            attempts.append(per)
            if all(r["stable"] for r in per):
                break
        notes = [self.combine([a[i] for a in attempts]) for i in range(len(keys))]
        sag = []
        for r in notes:
            ref = median(solo.get((r["key"], pwm), []))
            sag.append(round(r["level_db"] - ref, 2) if r["sounded"] and ref is not None else None)
        return {"size": len(keys), "pwm": pwm, "keys": keys, "sag_db": sag,
                "silent": [r["key"] for r in notes if not r["sounded"]]}

    # ---- T9 heat drift ---------------------------------------------------
    def t9(self) -> None:
        k = self.ref_key
        fl, top = self.floor_top(k)
        pwm = (fl + top) // 2 if fl is not None else DEFAULT_MID_PWM
        self.say(f"T9 heat drift: {T9_STRIKES} strikes of key {k} at PWM {pwm}, one every {T9_PERIOD_MS} ms")
        strikes = []
        t_first = self.clock.now_ns() + 100_000_000
        for i in range(T9_STRIKES):
            self.clock.sleep_until(t_first + i * T9_PERIOD_MS * 1_000_000)
            strikes.append(self.en.energize([k], [(pwm, STRIKE_MS)]))
        pts = []
        for i, s in enumerate(strikes):
            t0 = s.t_cmd_ns - int(an.PRE_MS * 1e6)
            seg = self.audio.segment(t0, s.t_cmd_ns + int(POST_MS * 1e6))
            r = analyze_strike(Envelopes(seg, t0, s.t_cmd_ns, k))
            self.write_raw({"test": "T9", "key": k, "pwm": pwm, "index": i, "t_cmd_ns": s.t_cmd_ns,
                            "achieved_on_ms": s.achieved_on_ms, **r})
            pts.append({"index": i, "t_s": round((s.t_cmd_ns - strikes[0].t_cmd_ns) / 1e9, 2),
                        # strikes 400 ms apart: the last one's tail sits in the baseline, so
                        # the level is the band's peak after the command, sounded or not
                        "level_db": r["level_db"], "onset_ms": r["onset_ms"]})
        fit = linfit([p["t_s"] for p in pts], [p["level_db"] for p in pts])
        first = median([p["level_db"] for p in pts[:10]])
        last = median([p["level_db"] for p in pts[-10:]])
        self.results["T9"] = {"key": k, "pwm": pwm, "points": pts,
                              "trend_db_per_min": round(fit["slope"] * 60, 2) if fit else None,
                              "last_minus_first_db": round(last - first, 2)
                              if first is not None and last is not None else None}
        self.say(f"  level change over the run: {self.results['T9']['last_minus_first_db']} dB")

    # ---- the run ---------------------------------------------------------
    def block(self, name: str, fn: Callable, *args) -> None:
        self.counters.check(f"before {name}")
        fn(*args)
        self.counters.check(f"after {name}")

    def run(self, tests: List[str], keys_t1: List[int], keys_rest: List[int], info: Dict,
            keys_ts: Sequence[int] = ALL_KEYS) -> None:
        keys_t1, keys_rest = strike_order(keys_t1), strike_order(keys_rest)
        try:
            self.t0(info)
            t1_keys = list(keys_t1) if "T1" in tests or "T2" in tests else []
            need_t1 = [k for k in keys_rest if k not in t1_keys] if "T3" in tests else []
            if t1_keys or need_t1:
                self.block("T1", self.t1, strike_order(sorted(set(t1_keys) | set(need_t1))))
            if "TS" in tests:
                self.block("TS", self.ts, list(keys_ts))
            rest = [k for k in keys_rest if self.usable(k)]
            if "T3" in tests:
                self.block("T3", self.t3, [k for k in rest if self.usable(k)])
            if "T4" in tests:
                self.block("T4", self.t4, [k for k in rest if self.usable(k)])
            if "T5" in tests:
                self.block("T5", self.t5, [k for k in rest if self.usable(k)])
            if "T7" in tests:
                self.block("T7", self.t7, [k for k in rest if self.usable(k)])
            if "T8" in tests:
                self.block("T8", self.t8)
            if "T9" in tests:
                self.block("T9", self.t9)
        except BenchStop as e:
            self.stopped = str(e)
            self.findings.insert(0, f"The bench stopped early: {e}")
            self.say(f"STOPPED: {e}")
        finally:
            self.console.all_off()
            self.raw.close()

    def what_to_set(self) -> Dict:
        """Recommendations for the person (the bench writes none of them),
        each with the numbers behind it."""
        R = self.results
        out: Dict = {}
        gaps = {k: v["fastest_gap_ms"] for k, v in R["T5"].items() if not v["undamped"]}
        known = [g for g in gaps.values() if g is not None]
        if known:
            out["gap"] = {"value": int(5 * np.ceil(max(known) / 5)),
                          "why": f"the largest smallest-clean-repeat gap over the damped test keys "
                                 f"({max(known)} ms), rounded up to 5 ms",
                          "per_key_ms": gaps}
        holds = {k: v["lowest_hold_pwm"] for k, v in R["T7"].items()}
        hk = [h for h in holds.values() if h is not None]
        if hk:
            out["holdpwm"] = {"value": int(50 * np.ceil(max(hk) * 1.25 / 50)),
                              "why": f"the highest lowest-holding PWM over the test keys ({max(hk)}) "
                                     "x 1.25 for margin, rounded up to 50",
                              "per_key_pwm": holds}
        # The largest strike delay, from settings measured robustly: TS's steps
        # (two strikes, a third when they disagree, median) or, without TS,
        # T1's per-key delay at the floor. A single strike can be a false onset
        # (music in the band), so the slowest single strike is reported but not used.
        cands = [(ms, "TS", k, v["pwms"][i]) for k, v in (R["TS"].get("keys") or {}).items()
                 for i, ms in enumerate(v["raw_ms"])]
        if not cands:
            cands = [(v["delay_floor_ms"], "T1", k, v.get("delay_floor_pwm")) for k, v in R["T1"].items()
                     if v.get("delay_floor_ms") is not None]
        if cands:
            ms, test, key, pwm = max(cands)
            out["holdafter"] = {
                "value": int(np.ceil(ms + 20)),
                "why": f"the largest strike delay measured ({ms:.0f} ms: key {key} at PWM {pwm}, median of "
                       f"its {test} strikes) plus 20 ms. The current must not drop before the hammer has "
                       "struck; the firmware's default of 80 ms may be too early for soft notes. (The delay "
                       "includes a few ms of USB and microphone latency, which errs on the safe side.)",
                "largest_delay_ms": ms, "slowest_single_strike": self.max_delay}
        t4 = [v for v in R["T4"].values() if v.get("range_db") is not None and v.get("pwm_range_db") is not None]
        if t4:
            pr = float(np.mean([v["range_db"] for v in t4]))
            wr = float(np.mean([v["pwm_range_db"] for v in t4]))
            ps = mean_or_none([v["soft_spread_db"] for v in t4])
            ws = mean_or_none([v["pwm_soft_spread_db"] for v in t4])
            wider = "pulse length" if pr > wr + 1 else ("PWM" if wr > pr + 1 else "neither (within 1 dB)")
            steadier = ("pulse length" if ps is not None and ws is not None and ps < ws - 0.3 else
                        "PWM" if ps is not None and ws is not None and ws < ps - 0.3 else "neither clearly")
            out["soft_notes"] = {
                "value": f"wider range: {wider}; steadier at the soft end: {steadier}",
                "why": f"over {len(t4)} keys: range {pr:.1f} dB by pulse length against {wr:.1f} dB by PWM; "
                       f"spread of repeated soft strikes {ps} dB by pulse length against {ws} dB by PWM",
                "pulse_range_db": round(pr, 2), "pwm_range_db": round(wr, 2),
                "pulse_soft_spread_db": ps, "pwm_soft_spread_db": ws}
        h = self.counters.history
        if h:
            rises = [(a["where"], b["where"], b["i2cfails"] - a["i2cfails"], b["trips"] - a["trips"])
                     for a, b in zip(h, h[1:]) if b["i2cfails"] > a["i2cfails"] or b["trips"] > a["trips"]]
            if rises:
                a, b, f, t = rises[0]
                verdict = (f"I2C failures rose by {f} and watchdog trips by {t} between '{a}' and '{b}'. "
                           "Keep Full Power on and do not turn on holdpwm until this is understood.")
            else:
                verdict = (f"no rise in i2cfails ({h[0]['i2cfails']}) or trips ({h[0]['trips']}) over "
                           f"{len(h)} reads, across {self.en.strikes} strikes, all with PWM")
            out["i2c"] = {"value": "rose" if rises else "steady", "why": verdict}
        return out

    def summary(self, args_info: Dict) -> Dict:
        return {
            "args": args_info,
            "started_ns": self.t_start_ns,
            "duration_s": round((self.clock.now_ns() - self.t_start_ns) / 1e9, 1),
            "strikes": self.en.strikes,
            "stopped": self.stopped,
            "findings": self.findings,
            "skipped": {str(k): v for k, v in sorted(self.skipped.items())},
            "dead": sorted(self.en.dead),
            "missing": sorted(self.en.missing),
            "counters": self.counters.history,
            "what_to_set": self.what_to_set(),
            "results": json.loads(json.dumps(self.results, default=str)),
            "notes": ["Delays are from the serial write to the sound onset. They include an unknown "
                      "constant of a few ms (USB and microphone latency); differences between "
                      "strikes are accurate.",
                      "Levels are the key's pitch band in dB on the microphone (dBFS); only "
                      "differences between them mean anything."],
        }


def partials_hit(a: int, b: int) -> bool:
    """Does any of key a's first six partials fall in key b's analysis bands?"""
    for h in range(1, 7):
        f = h * an.f0(a)
        for hb in an.harmonics(b):
            fb = hb * an.f0(b)
            if abs(12 * np.log2(f / fb)) < 0.75:
                return True
    return False


def strike_order(keys: Sequence[int]) -> List[int]:
    """Round-robin order for a test pass: each key is followed by one whose
    bands the previous two keys' ringing tails do not reach, so a strike's
    baseline is not the last strike's decay. Greedy; far-apart keys first."""
    left = list(keys)
    order: List[int] = []
    while left:
        recent = order[-2:]
        ok = [k for k in left if not any(partials_hit(r, k) or partials_hit(k, r) for r in recent)]
        pool = ok or left
        k = max(pool, key=lambda c: min([abs(c - r) for r in recent] or [0]))
        order.append(k)
        left.remove(k)
    return order


# ---- per-key summaries --------------------------------------------------------

def summarize_t1(pts: List[Dict]) -> Dict:
    by: Dict[int, List[Dict]] = {}
    for p in pts:
        by.setdefault(p["pwm"], []).append(p)
    curve = []
    for pwm in sorted(by):
        ps = by[pwm]
        snd = [p for p in ps if p["sounded"]]
        curve.append({"pwm": pwm, "n": len(ps), "sounded": len(snd),
                      "level_db": median([p["level_db"] for p in snd]),
                      "onset_ms": median([p["onset_ms"] for p in snd]),
                      "spread_db": spread([p["level_db"] for p in snd]),
                      "low_confidence": any(p["confidence"] == "low" for p in ps),
                      "sure_misses": sum(1 for p in ps if not p["sounded"] and p["confidence"] != "low")})
    floor = None
    for c in reversed(curve):           # lowest PWM from which every strike sounded
        if c["sure_misses"] > 0:        # (a miss under a noisy baseline proves nothing)
            break
        if c["sounded"]:
            floor = c["pwm"]
    out = {"curve": curve, "floor": floor, "top": None, "range_db": None, "loudest_db": None,
           "level_floor_db": None, "delay_floor_ms": None, "delay_top_ms": None,
           "delay_soft_minus_hard_ms": None, "delay_fit": None}
    if floor is None:
        return out
    usable = [c for c in curve if c["pwm"] >= floor and c["level_db"] is not None]
    loud = max(c["level_db"] for c in usable)
    top = next(c for c in usable if c["level_db"] >= loud - 1.0)
    fl = usable[0]
    # Delay at the top: every strike at the top level or above (all as loud).
    d_top = median([p["onset_ms"] for p in pts if p["sounded"] and p["pwm"] >= top["pwm"]])
    # Delay "at the floor": the lowest level with a clean onset time.
    fl_d = next((c for c in usable if c["onset_ms"] is not None), fl)
    span = [p for p in pts if p["sounded"] and p["onset_ms"] is not None
            and floor <= p["pwm"] <= top["pwm"]]
    out.update(top=top["pwm"], loudest_db=round(loud, 2), level_floor_db=round(fl["level_db"], 2),
               range_db=round(loud - fl["level_db"], 2),
               delay_floor_ms=rnd(fl_d["onset_ms"]), delay_floor_pwm=fl_d["pwm"],
               delay_top_ms=rnd(d_top),
               delay_soft_minus_hard_ms=rnd(fl_d["onset_ms"] - d_top)
               if fl_d["onset_ms"] is not None and d_top is not None else None,
               delay_fit={"per_1000_pwm": linfit([p["pwm"] / 1000 for p in span],
                                                 [p["onset_ms"] for p in span]),
                          "per_db": linfit([p["level_db"] for p in span],
                                           [p["onset_ms"] for p in span])})
    return out


def summarize_t4(pts: List[Dict], t1: Optional[Dict]) -> Dict:
    by: Dict[int, List[Dict]] = {}
    for p in pts:
        by.setdefault(p["length_ms"], []).append(p)
    curve = []
    for L in sorted(by):
        ps = by[L]
        snd = [p for p in ps if p["sounded"]]
        curve.append({"length_ms": L, "n": len(ps), "sounded": len(snd),
                      "sure_misses": sum(1 for p in ps if not p["sounded"] and p["confidence"] != "low"),
                      "achieved_on_ms": median([p["achieved_on_ms"] for p in ps]),
                      "level_db": median([p["level_db"] for p in snd]),
                      "onset_ms": median([p["onset_ms"] for p in snd]),
                      "spread_db": spread([p["level_db"] for p in snd])})
    shortest = None
    for c in reversed(curve):
        if c["sure_misses"] > 0:
            break
        if c["sounded"]:
            shortest = c["length_ms"]
    out = {"curve": curve, "shortest_ms": shortest, "range_db": None, "pwm_range_db": None,
           "soft_spread_db": None, "pwm_soft_spread_db": None,
           "delay_short_ms": None, "delay_long_ms": None}
    if shortest is not None:
        ok = [c for c in curve if c["length_ms"] >= shortest and c["level_db"] is not None]
        loud = max(c["level_db"] for c in ok)
        out["range_db"] = round(loud - ok[0]["level_db"], 2)
        out["delay_short_ms"] = ok[0]["onset_ms"]
        out["delay_long_ms"] = ok[-1]["onset_ms"]
        out["soft_spread_db"] = mean_or_none([c["spread_db"] for c in ok[:3]])
    if t1 and t1.get("floor") is not None:
        out["pwm_range_db"] = t1["range_db"]
        # The same for PWM: T1's levels near the floor were struck two or three times.
        soft = [c for c in t1["curve"] if c["pwm"] >= t1["floor"] and c["spread_db"] is not None][:3]
        out["pwm_soft_spread_db"] = mean_or_none([c["spread_db"] for c in soft])
    return out


def nonincreasing(ys: Sequence[float]) -> List[float]:
    """Least-squares fit of ys that never rises (pool adjacent violators):
    a harder step never sounds later than a softer one."""
    blocks: List[List[float]] = []          # [mean, count]
    for y in ys:
        blocks.append([float(y), 1.0])
        while len(blocks) > 1 and blocks[-1][0] > blocks[-2][0]:
            m2, n2 = blocks.pop()
            m1, n1 = blocks.pop()
            blocks.append([(m1 * n1 + m2 * n2) / (n1 + n2), n1 + n2])
    out: List[float] = []
    for m, n in blocks:
        out += [m] * int(n)
    return out


def lowest_consistent(points: List[Tuple[float, bool]], share: float = 0.8) -> Optional[float]:
    """The lowest setting that passed, with at least `share` of the settings
    above it passing too: one odd reading (a note of the room's music landing
    in the band) neither ends the run early nor extends it."""
    pts = sorted(points)
    for i, (x, ok) in enumerate(pts):
        above = [o for _, o in pts[i:]]
        if ok and sum(above) >= share * len(above):
            return x
    return None


def rnd(x, nd=2):
    return None if x is None else round(x, nd)


def spread(xs: List[float]) -> Optional[float]:
    """Max minus min of repeated strikes at one setting (None for fewer than two)."""
    xs = [x for x in xs if x is not None]
    return round(max(xs) - min(xs), 2) if len(xs) >= 2 else None


def mean_or_none(xs) -> Optional[float]:
    xs = [x for x in xs if x is not None]
    return round(float(np.mean(xs)), 2) if xs else None


# ---- setup -------------------------------------------------------------------

def find_port() -> str:
    ports = sorted(glob.glob("/dev/cu.usbmodem*"))
    if len(ports) == 1:
        return ports[0]
    if not ports:
        sys.exit("No piano controller found (/dev/cu.usbmodem*). Plug in the USB cable or pass --port.")
    sys.exit("More than one USB serial device: " + ", ".join(ports) + ". Pass --port.")


def parse_keys(text: str) -> List[int]:
    keys = []
    for part in text.split(","):
        part = part.strip()
        if "-" in part:
            a, b = part.split("-")
            keys += list(range(int(a), int(b) + 1))
        elif part:
            keys.append(int(part))
    bad = [k for k in keys if not 24 <= k <= 107]
    if bad:
        sys.exit(f"keys must be MIDI 24..107, not {bad}")
    return sorted(set(keys))


def parse_args(argv=None):
    p = argparse.ArgumentParser(description="Measure what the piano's solenoids can do.")
    prof = p.add_mutually_exclusive_group()
    prof.add_argument("--quick", action="store_true", help="12 keys, every test (the default)")
    prof.add_argument("--full", action="store_true", help="T1/T2 on all 84 keys, the rest on the 12")
    p.add_argument("--keys", help="keys to test, e.g. 60,64,67 or 48-59 (all tests)")
    p.add_argument("--tests", help="tests to run, e.g. T1,T4 (default T1,T2,T3,T4,T5,T7,T8)")
    p.add_argument("--thermal", action="store_true", help="add T9, the heat-drift run")
    p.add_argument("--keep-audio", action="store_true", help="save the session as session.wav")
    p.add_argument("--port", help="the controller's serial port (default: the one /dev/cu.usbmodem*)")
    p.add_argument("--audio-device", help="microphone name or number (default: the system input)")
    p.add_argument("--yes", action="store_true", help="start without the stand-clear question")
    p.add_argument("--write-delays", metavar="DELAYS_JSON",
                   help="write a TS run's strike delays to the piano (stepdelay + save); strikes nothing")
    p.add_argument("--simulate", action="store_true", help="run against the built-in fake piano")
    p.add_argument("--selftest", action="store_true", help="check the analysis and safety rules on the fake piano")
    p.add_argument("--seed", type=int, default=1, help="fake piano seed (--simulate/--selftest)")
    return p.parse_args(argv)


def choose(args) -> Tuple[List[str], List[int], List[int], str]:
    tests = DEFAULT_TESTS[:] if not args.tests else [t.strip().upper() for t in args.tests.split(",")]
    bad = [t for t in tests if t not in ALL_TESTS]
    if bad:
        sys.exit(f"unknown tests {bad}; choose from {ALL_TESTS}")
    if args.thermal and "T9" not in tests:
        tests.append("T9")
    if args.keys:
        keys = parse_keys(args.keys)
        return tests, keys, keys, "custom"
    if args.full:
        return tests, ALL_KEYS, QUICK_KEYS, "full"
    return tests, QUICK_KEYS, QUICK_KEYS, "quick"


def ts_keys(args) -> List[int]:
    """TS runs on all 84 keys in both profiles, or on --keys when given."""
    return parse_keys(args.keys) if args.keys else ALL_KEYS


def estimate_minutes(tests, keys_t1, keys_rest, n_ts: int = 84) -> float:
    """Rough, from the simulation's timing (a strike and its analysis take
    about 0.55 s; T7's 700 ms holds about 1 s). TS assumes 4 steps per key."""
    s = 0.0
    if "TS" in tests:
        s += n_ts * 4 * 2.2 * 0.55
    if "T1" in tests or "T2" in tests:
        s += len(keys_t1) * 21 * 0.55
    if "T3" in tests:
        s += len(keys_rest) * 18 * 0.6
    if "T4" in tests:
        s += len(keys_rest) * 24 * 0.55
    if "T5" in tests:
        s += len(keys_rest) * 11 * 0.65
    if "T7" in tests:
        s += len([k for k in keys_rest if k < UNDAMPED_FROM]) * 15 * 1.05
    if "T8" in tests:
        s += 60 * 0.8
    if "T9" in tests:
        s += 40
    return s / 60.0


def run_bench(args, console: Console, audio, clock, out_dir: str, say=print) -> Bench:
    """Shared by the real run and the simulation: everything after the
    console answers."""
    tests, keys_t1, keys_rest, profile = choose(args)
    hold = console.get("hold")
    ota = console.get("ota")
    fw = console.get("fw")
    boards = console.get("boards") or ""
    if hold is None:
        raise BenchStop("the piano did not answer `get hold`")
    if ota == "pending":
        raise BenchStop("the piano's firmware was just updated and has not confirmed itself yet; "
                        "the bench will not start during a firmware update. Try again in a minute.")
    en = Energizer(console, clock, int(hold))
    for i, state in enumerate(boards.split(",")):
        if state.strip().upper() == "MISSING":
            en.missing.update(board_keys(i))
    counters = CounterGuard(console)
    bench = Bench(console, en, counters, audio, clock, out_dir, say)
    for k in sorted(en.missing):
        bench.skipped[k] = "its power board is MISSING"
    info = {"fw": fw, "boards": boards, "hold_ms": int(hold), "ota": ota, "profile": profile,
            "tests": tests, "dump": console.dump()}
    say(f"Firmware {fw}, boards {boards}, hold watchdog {hold} ms, profile {profile}, tests {','.join(tests)}")
    bench.run(tests, [k for k in keys_t1], [k for k in keys_rest], info, keys_ts=ts_keys(args))
    return bench


def write_outputs(bench: Bench, out_dir: str, args_info: Dict, say=print) -> Dict:
    import report
    summary = bench.summary(args_info)
    with open(os.path.join(out_dir, "summary.json"), "w") as f:
        json.dump(summary, f, indent=1, default=str)
    with open(os.path.join(out_dir, "report.html"), "w") as f:
        f.write(report.render(summary))
    say(f"Results: {out_dir}  (report.html, summary.json, raw.jsonl)")
    return summary


def new_out_dir(tag: str = "") -> str:
    stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
    d = os.path.join(HERE, "results", stamp + tag)
    os.makedirs(d, exist_ok=True)
    return d


def main(argv=None) -> int:
    args = parse_args(argv)
    if args.selftest:
        import selftest
        return selftest.main(args)
    if args.simulate:
        import selftest
        return selftest.simulate(args)
    if args.write_delays:
        return write_delays_main(args)

    tests, keys_t1, keys_rest, profile = choose(args)
    port = args.port or find_port()
    minutes = estimate_minutes(tests, keys_t1, keys_rest, len(ts_keys(args)))
    print(f"Solenoid bench, {profile} profile: tests {','.join(tests)}, about {minutes:.0f} minutes.")
    print(f"Controller {port}; microphone: {args.audio_device or 'the system input'}.")
    # The tablet's power watches don't know about strikes sent over USB: they see
    # the supply draw with no note sent, cut the 24 V as a fault and start a
    # 10-minute cool-down. Said every time, --yes or not.
    print("BEFORE YOU START: the tablet would read these strikes as a power fault and cut the 24 V.")
    print("  On the tablet: Piano > Power plug > switch OFF \"Switch the 24 V with the plug\",")
    print("  and plug the 24 V supply straight into the wall. Stay at the piano while this runs:")
    print("  the smart plug is not protecting it. Switch that setting back ON when the bench ends.")
    if not args.yes:
        print("The piano will strike its own keys. Keep hands clear of the keys and the action,")
        print("and keep the room as quiet as you can. Ctrl-C stops it safely at any time.")
        if input("Type go to start: ").strip().lower() != "go":
            print("Not started.")
            return 1

    out_dir = new_out_dir()
    from audio_io import MicAudio
    audio = MicAudio(device=args.audio_device,
                     keep_path=os.path.join(out_dir, "session.wav") if args.keep_audio else None)
    audio.start()
    clock = RealClock()
    link = SerialLink(port)
    console = Console(link, clock)
    guard = ExitGuard(console)
    bench = None
    code = 0
    try:
        fw = console.wait_console(10.0)
        if not fw:
            print("The piano's console did not answer `get fw` within 10 s.")
            return 2
        if not console.all_off():
            print("The piano did not confirm `off` at the start; not running.")
            return 2
        bench = run_bench(args, console, audio, clock, out_dir)
        code = 0 if bench.stopped is None else 3
    except BenchStop as e:
        print(f"STOPPED: {e}")
        code = 3
    finally:
        guard.release_all()
        audio.stop()
        if bench is not None:
            write_outputs(bench, out_dir, vars(args))
        link.close()
        print("NOW: put the 24 V supply back on the smart plug and switch")
        print("  Piano > Power plug > \"Switch the 24 V with the plug\" back ON.")
    return code


def write_delays_main(args) -> int:
    """--write-delays: no microphone, no strike; the console only accepts
    reads, stepdelay and save (piano_console.WRITE_ALLOWED)."""
    import write_delays
    port = args.port or find_port()
    clock = RealClock()
    link = SerialLink(port)
    try:
        console = Console(link, clock, write_mode=True)
        if not console.wait_console(10.0):
            print("The piano's console did not answer `get fw` within 10 s.")
            return 2
        return write_delays.run(console, args.write_delays)
    except BenchStop as e:
        print(f"STOPPED: {e}")
        return 3
    finally:
        link.close()


if __name__ == "__main__":
    sys.exit(main())
