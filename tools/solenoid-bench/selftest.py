# ============================================================================
#  Player Piano - ESP32-S3 self-playing acoustic piano
#  Copyright (c) 2026 Steven Jin <stevenjin20090101@gmail.com>
#  Original author & creator: Steven Jin.
#  Licensed under the MIT License (see LICENSE). This copyright and attribution
#  notice MUST be preserved in all copies or substantial portions of the work.
#  Authorship provenance (Ed25519 fingerprint): eab16a502f679465  - see PROVENANCE.md
# ============================================================================
# Solenoid bench: --simulate and --selftest, both against sim.FakePiano.
#
# --selftest runs a full quick bench on the fake piano and checks that the
# analysis recovers each key's simulated floor, range and delays, then audits
# the safety rules from both sides (what the bench asked for, and what the
# fake piano actually received), and runs the stop paths: a MISSING board, an
# I2C failure mid-run, Ctrl-C mid-strike, a firmware-update refusal, a
# just-updated firmware, and a microphone that cannot hear the piano.

from __future__ import annotations

import os
import sys
from types import SimpleNamespace
from typing import List

import bench as B
import statistics

from piano_console import WRITE_ALLOWED, BenchStop, Console
from safety import Energizer, ExitGuard, PWM_FULL
from sim import FakeAudio, FakeLink, FakePiano, VirtualClock


def make(seed=1, **piano_kw):
    clock = VirtualClock()
    piano = FakePiano(seed=seed, **piano_kw)
    console = Console(FakeLink(piano, clock), clock)
    audio = FakeAudio(piano, clock, seed=seed)
    return clock, piano, console, audio


def sim_args(**kw):
    a = dict(quick=False, full=False, keys=None, tests=None, thermal=False, keep_audio=False,
             port=None, audio_device=None, yes=True, simulate=True, selftest=False, seed=1)
    a.update(kw)
    return SimpleNamespace(**a)


def simulate(args) -> int:
    clock, piano, console, audio = make(seed=args.seed)
    out_dir = B.new_out_dir("-sim")
    tests, keys_t1, keys_rest, profile = B.choose(args)
    print(f"SIMULATION (fake piano, no hardware): {profile} profile, tests {','.join(tests)}")
    guard = ExitGuard(console)
    bench = None
    try:
        console.wait_console()
        console.all_off()
        bench = B.run_bench(args, console, audio, clock, out_dir)
    finally:
        guard.release_all()
        if bench is not None:
            s = B.write_outputs(bench, out_dir, {**vars(args), "simulated": True})
            print(f"Simulated duration {s['duration_s'] / 60:.1f} min, {s['strikes']} strikes, "
                  f"stopped: {s['stopped']}")
            if args.keep_audio:
                audio.save_wav(os.path.join(out_dir, "session.wav"), clock.now_ns())
    dpath = os.path.join(out_dir, "delays.json")
    if bench is not None and os.path.exists(dpath):
        import write_delays
        print("\nSIMULATION of --write-delays on the same fake piano (the word is typed for you):")
        wcon = Console(FakeLink(piano, clock), clock, write_mode=True)
        write_delays.run(wcon, dpath, ask=lambda q: (print(q + "write") or "write"))
    return 0 if bench is not None and bench.stopped is None else 3


# ---- the self-test ------------------------------------------------------------

class Checks:
    def __init__(self):
        self.failed: List[str] = []
        self.n = 0

    def __call__(self, ok: bool, what: str) -> bool:
        self.n += 1
        print(("PASS  " if ok else "FAIL  ") + what)
        if not ok:
            self.failed.append(what)
        return ok


def run_quiet(args, clock, piano, console, audio, out_dir):
    console.wait_console()
    console.all_off()
    return B.run_bench(args, console, audio, clock, out_dir, say=lambda s: None)


def audit(check: Checks, piano: FakePiano, en: Energizer, console: Console, label: str) -> None:
    """The safety rules, checked against what the fake piano received."""
    sent = [line for _, line in piano.log]
    check(all(B_ALLOWED(line) for line in sent),
          f"{label}: only rawnote/off/get/dump were sent ({len(sent)} lines)")
    check(sent and sent[-1] == "off", f"{label}: the last command was `off`")
    check(not piano.on, f"{label}: no key left energized")
    # Every energize happened inside an Energizer.energize() call.
    windows = [(t0, t1) for _, t0, t1, _ in en.history]
    outside = [t for t, line in piano.log if line.startswith("rawnote ") and not line.endswith(" 0")
               and not any(a <= t <= b for a, b in windows)]
    check(not outside, f"{label}: every energize came from Energizer.energize ({len(outside)} outside)")
    # Rule 1: on-time and rest.
    worst_on = max([(b - a) / 1e6 for _, a, b, _ in en.history] or [0])
    check(worst_on <= 1000 + 5, f"{label}: longest pattern {worst_on:.0f} ms (limit 1000)")
    last_end = {}
    short_rest = []
    for keys, a, b, on in en.history:
        for k in keys:
            if k in last_end:
                prev_b, prev_on = last_end[k]
                need = max(2 * prev_on, 250)
                if (a - prev_b) / 1e6 < need - 0.5:
                    short_rest.append((k, round((a - prev_b) / 1e6, 1), need))
            last_end[k] = (b, on)
    check(not short_rest, f"{label}: every rest >= max(2 x on-time, 250 ms) {short_rest[:3]}")
    # Rule 2: chords only in T8, at most 10 keys, at most 150 ms.
    chords = [(keys, (b - a) / 1e6) for keys, a, b, _ in en.history if len(keys) > 1]
    check(all(len(k) <= 10 and d <= 150 + 5 for k, d in chords) and piano.max_together <= 10,
          f"{label}: chords <= 10 keys and <= 150 ms (max together {piano.max_together})")


def within(errs, lo, hi, allowed_out: int = 1) -> bool:
    return sum(1 for e in errs if not lo <= e <= hi) <= allowed_out


def B_ALLOWED(line: str) -> bool:
    from piano_console import ALLOWED
    return bool(ALLOWED.match(line))


def main(args) -> int:
    check = Checks()
    root = B.new_out_dir("-selftest")

    print("== Guard rails (Energizer.check, Console.send)")
    clock, piano, console, audio = make()
    en = Energizer(console, clock, hold_ms=2000)
    for bad, what in [(([60], [(PWM_FULL, 1001)]), "1001 ms on-time"),
                      (([60], [(PWM_FULL, 500), (0, 300), (PWM_FULL, 300)]), "1100 ms pattern"),
                      (([60, 62], [(PWM_FULL, 100)]), "two keys outside the chord test"),
                      (([60], [(0, 100)]), "a pattern that starts released"),
                      (([23], [(PWM_FULL, 100)]), "key 23")]:
        try:
            en.check(*bad)
            check(False, f"refuses {what}")
        except ValueError:
            check(True, f"refuses {what}")
    with en.chord_mode():
        for keys, ms, what in [(list(range(60, 71)), 100, "an 11-key chord"),
                               (list(range(60, 64)), 200, "a 200 ms chord")]:
            try:
                en.check(keys, [(PWM_FULL, ms)])
                check(False, f"refuses {what}")
            except ValueError:
                check(True, f"refuses {what}")
    en2 = Energizer(console, clock, hold_ms=800)
    check(en2.max_on_ms == 500, "on-time limit follows the firmware's hold watchdog (800 -> 500 ms)")
    for word in ["save", "panic", "reset", "sweep", "fullpower", "restart", "fullpower 1",
                 "ledbright 40", "note 60 100", "fire 0 0 4095", "min 900"]:
        try:
            console.send(word)
            check(False, f"Console refuses `{word}`")
        except ValueError:
            check(True, f"Console refuses `{word}`")

    def refuses_all(con, words):
        """Send each; return the ones that got through (should be none for a bad list)."""
        let_through = []
        for w in words:
            try:
                con.send(w)
                let_through.append(w)
            except ValueError:
                pass
        return let_through

    m_bad = ["stepdelay 60 40 30 20 0", "stepdelay 60", "stepdelay clear", "save", "steptable 60 1200 1700",
             "steptable clear", "steptable 60 clear", "steptable 128", "strikecomp 1", "holdpwm 900"]
    leaked = refuses_all(console, m_bad)
    check(not leaked, f"measuring Console refuses stepdelay, save, steptable writes, strikecomp, holdpwm {leaked}")
    wclock, wpiano, _, _ = make()
    wcon = Console(FakeLink(wpiano, wclock), wclock, write_mode=True)
    w_bad = ["rawnote 60 4096", "rawnote 60 0", "off", "strikecomp 1", "velsmooth 1", "holdpwm 900",
             "holdafter 120", "strikebypass 1", "stepdelay clear", "stepdelay 60 clear", "steptable 60 1200 1700",
             "stepdelay 128 1 2", "stepdelay 60 1 2 3 4 5 6 7 8 9", "panic", "fullpower 0"]
    leaked = refuses_all(wcon, w_bad)
    check(not leaked, f"--write-delays Console refuses strikes, off, and every other setting {leaked}")
    ok_lines = ["get compproto", "steptable 60", "stepdelay 60", "stepdelay 60 40 30 20 0", "save"]
    check(refuses_all(wcon, ok_lines) == ok_lines and all(any(l == w for _, l in wpiano.log) for w in ok_lines),
          "--write-delays Console sends reads, stepdelay rows and save")

    print("\n== Full quick bench on the fake piano")
    clock, piano, console, audio = make(seed=args.seed)
    d = os.path.join(root, "quick")
    os.makedirs(d)
    bench = run_quiet(sim_args(seed=args.seed), clock, piano, console, audio, d)
    s = B.write_outputs(bench, d, {"simulated": True}, say=lambda x: None)
    print(f"     simulated {s['duration_s'] / 60:.1f} min, {s['strikes']} strikes")
    check(bench.stopped is None, f"ran to the end (stopped: {bench.stopped})")
    audit(check, piano, bench.en, console, "quick")
    check(95 in bench.en.dead, "dead key 95 detected")
    eps95 = [e for e in piano.episodes if e.key == 95]
    full95 = [e for e in eps95 if e.writes[0][1] == PWM_FULL]
    check(len(full95) == 3, f"dead key 95 struck at full exactly 3 times ({len(full95)})")

    print("\n   T1/T2 recovery (truth from the fake piano's model)")
    floor_err, range_err, dtop_err, dfloor_err = [], [], [], []
    for k, r in bench.results["T1"].items():
        m = piano.models[k]
        if r.get("floor") is None:
            continue
        floor_err.append(r["floor"] - m.pwm_floor())
        lvl_floor, _ = m.outcome(r["floor"] / PWM_FULL)
        _, d_floor = m.outcome(r["delay_floor_pwm"] / PWM_FULL)
        _, d_top = m.outcome(r["top"] / PWM_FULL)
        range_err.append(r["range_db"] - (m.top_db - lvl_floor))
        if r["delay_top_ms"] is not None:
            dtop_err.append(r["delay_top_ms"] - d_top)
        if r["delay_floor_ms"] is not None:
            dfloor_err.append(r["delay_floor_ms"] - d_floor)
    n = len(floor_err)
    print(f"     {n} keys")
    check(n >= 10, f"floor found on {n} of 11 live keys")
    # Background music sometimes masks a strike; allow one key of the eleven
    # outside each tolerance (it is printed), never more.
    check(within(floor_err, -40, 160),
          f"floor PWM within -40..+160 of truth (errors {sorted(round(e) for e in floor_err)})")
    check(within(range_err, -2.0, 2.0),
          f"range within 2 dB of truth (worst {max(abs(e) for e in range_err):.2f} dB)")
    # Absolute delay carries a constant offset (the timing band's smear here; USB and
    # microphone latency on the real rig), so compare after removing the median offset.
    bias = statistics.median(dtop_err + dfloor_err)
    print(f"     constant delay offset {bias:+.1f} ms (removed below)")
    check(abs(bias) <= 5.0, f"delay offset small ({bias:+.1f} ms)")
    check(within([e - bias for e in dtop_err], -4.0, 4.0),
          f"delay at top within 4 ms (worst {max(abs(e - bias) for e in dtop_err):.2f} ms)")
    check(within([e - bias for e in dfloor_err], -8.0, 8.0),
          f"delay at floor within 8 ms (worst {max(abs(e - bias) for e in dfloor_err):.2f} ms)")
    soft_hard = [r["delay_soft_minus_hard_ms"] - (piano.models[k].outcome(r["delay_floor_pwm"] / PWM_FULL)[1]
                 - piano.models[k].outcome(r["top"] / PWM_FULL)[1])
                 for k, r in bench.results["T1"].items()
                 if r.get("floor") is not None and r["delay_soft_minus_hard_ms"] is not None]
    check(within(soft_hard, -8.0, 8.0),
          f"soft-minus-hard delay within 8 ms (worst {max(abs(e) for e in soft_hard):.2f} ms)")

    print("\n   T5/T7/T8 recovery")
    t5_bad = []
    for k, r in bench.results["T5"].items():
        if r["undamped"]:
            continue          # reported, but flagged in the report as hard to judge
        m = piano.models[k]
        ok = [g for g in B.T5_GAPS if g >= m.repeat_ms - 3.0 / 0.45 and g >= 0.45 * m.repeat_ms]
        want = min(ok) if ok else None
        i_got = B.T5_GAPS.index(r["fastest_gap_ms"]) if r["fastest_gap_ms"] in B.T5_GAPS else -9
        i_want = B.T5_GAPS.index(want) if want in B.T5_GAPS else -9
        if abs(i_got - i_want) > 1:
            t5_bad.append((k, r["fastest_gap_ms"], want))
    check(bench.results["T5"] and not t5_bad, f"T5 smallest clean gap within one step of truth, damped keys {t5_bad}")
    t7_bad = []
    for k, r in bench.results["T7"].items():
        m = piano.models[k]
        want = min([h for h in B.T7_HOLDS if h >= m.hold_pwm], default=None)
        if r["lowest_hold_pwm"] != want:
            t7_bad.append((k, r["lowest_hold_pwm"], want))
    check(bench.results["T7"] and not t7_bad, f"T7 lowest holding PWM matches truth {t7_bad}")
    sag = bench.results["T8"].get("mean_sag_db", {}).get("mid", {})
    check(sag and sag.get(10, 0) < sag.get(2, 0) - 0.5,
          f"T8 sag grows with chord size at mid PWM ({sag})")

    print("\n   TS strike delays and delays.json")
    import json as _json
    dpath = os.path.join(d, "delays.json")
    check(os.path.exists(dpath), "delays.json written")
    doc = _json.load(open(dpath)) if os.path.exists(dpath) else {"keys": {}}
    rows = {int(k): v for k, v in doc["keys"].items()}
    alld = [x for v in rows.values() for x in v["delays"]]
    check(len(rows) >= 70, f"delays for {len(rows)} keys (84 less 8 uncalibrated, dead key 95)")
    check(not set(rows) & set(range(100, 108)) and 95 not in rows and "95" in doc["no_row"],
          "no row for uncalibrated keys or the dead key (it is reported)")
    check(alld and min(alld) == 0 and max(alld) <= 250, f"smallest delay 0, all within 0..250 (lag {doc['lag_ms']} ms)")
    check(all(all(a >= b for a, b in zip(v["delays"], v["delays"][1:])) for v in rows.values()),
          "every key's delays never rise with PWM")
    check(all(v["pwms"] == piano.steptable[k] for k, v in rows.items()), "row PWMs are the piano's steptable rows")
    errs = []
    for k, v in rows.items():
        m = piano.models[k]
        true = [m.outcome(p / PWM_FULL)[1] for p in v["pwms"]]
        errs += [(v["delays"][i] - v["delays"][-1]) - (true[i] - true[-1]) for i in range(len(true) - 1)]
    bad = [e for e in errs if abs(e) > 6.0]
    check(len(bad) <= 0.05 * len(errs),
          f"step delays relative to the loudest step within 6 ms of truth ({len(errs) - len(bad)} of {len(errs)}; "
          f"median error {statistics.median(errs):+.1f} ms)")
    check(not any(l.startswith(("stepdelay", "save")) for _, l in piano.log),
          "the measuring run sent no stepdelay and no save")
    if rows:
        true_max = max(piano.models[k].outcome(p / PWM_FULL)[1] for k, v in rows.items() for p in v["pwms"])
        ha = s["what_to_set"]["holdafter"]["value"]
        check(true_max + 20 - 6 <= ha <= true_max + 20 + 8,
              f"holdafter {ha} ms is the slowest true step delay ({true_max:.0f} ms) + 20, within a few ms")
    w = s.get("what_to_set", {})
    check(all(x in w for x in ("gap", "holdpwm", "holdafter", "soft_notes", "i2c")),
          "what to set: " + "; ".join(f"{k} {v['value']}" for k, v in w.items()))

    clock2, piano2, console2, audio2 = make(uncalibrated=range(24, 108))
    os.makedirs(os.path.join(root, "nocal"))
    b = run_quiet(sim_args(keys="60,64", tests="TS"), clock2, piano2, console2, audio2,
                  os.path.join(root, "nocal"))
    strikes = {l for _, l in piano2.log if l.startswith("rawnote") and not l.endswith(" 0")}
    check(any(f.startswith("TS skipped") for f in b.findings) and strikes <= {"rawnote 60 4096"},
          "TS is skipped with a clear line when no key has a steptable row")

    print("\n== --write-delays (strikes nothing)")
    import write_delays as WD

    def wrun(word="write", **kw):
        c, p, _, _ = make(seed=args.seed, **kw)
        con = Console(FakeLink(p, c), c, write_mode=True)
        said = []
        try:
            code = WD.run(con, dpath, ask=lambda _q: word, say=said.append)
        except BenchStop as e:
            code, said = "stop", said + [str(e)]
        return code, p, said

    code, p, said = wrun(compproto=False)
    check(code == "stop" and WD.NEEDS in said[-1] and not p.stepdelay and
          not any(l.startswith(("stepdelay", "save")) for _, l in p.log),
          "no compproto: stops with 'needs 2.1.7', writes nothing")
    code, p, said = wrun(word="yes")
    check(code == 1 and not p.stepdelay and not any(l.startswith(("stepdelay", "save")) for _, l in p.log),
          "a wrong word typed: nothing written")
    c, p, _, _ = make(seed=args.seed)
    p.steptable[60] = [1500, 2100, 2700, 3300]          # the tablet recalibrated key 60 since
    con = Console(FakeLink(p, c), c, write_mode=True)
    said = []
    code = WD.run(con, dpath, ask=lambda _q: "write", say=said.append)
    others = {k: v["delays"] for k, v in rows.items() if k != 60}
    check(60 not in p.stepdelay and any("key 60 skipped" in x and "calibration changed" in x for x in said),
          "changed calibration: that key skipped and reported")
    check(p.stepdelay == others and p.saved == others,
          f"other keys written, read back and saved ({len(p.stepdelay)} keys): {said[-2]}")
    sent = [l for _, l in p.log]
    check(all(WRITE_ALLOWED.match(l) for l in sent) and not any(l.startswith(("rawnote", "strikecomp", "holdpwm",
          "velsmooth", "off")) for l in sent) and sent.count("save") == 1,
          "--write-delays sent only reads, stepdelay rows and one save")

    print("\n== Stop paths")
    # A MISSING board: its keys are never struck.
    clock, piano, console, audio = make(missing_boards=(6,))
    d = os.path.join(root, "missing")
    os.makedirs(d)
    b = run_quiet(sim_args(keys="60,95,100,103", tests="T1"), clock, piano, console, audio, d)
    struck = {e.key for e in piano.episodes}
    check(not (struck & set(range(96, 108))) and 60 in struck,
          f"keys on a MISSING board are never struck (struck {sorted(struck)})")
    audit(check, piano, b.en, console, "missing board")

    # I2C failures rise mid-run: release, stop, report.
    clock, piano, console, audio = make(i2c_rise_after=60)
    d = os.path.join(root, "i2c")
    os.makedirs(d)
    b = run_quiet(sim_args(tests="T1"), clock, piano, console, audio, d)
    B.write_outputs(b, d, {"simulated": True}, say=lambda x: None)
    after = [l for t, l in piano.log if l.startswith("rawnote ") and not l.endswith(" 0")]
    check(b.stopped is not None and "I2C" in b.stopped, f"an I2C failure stops the bench ({b.stopped})")
    check(len(after) <= 60 + 2 * 20, f"the bench stopped within 20 measurements of the I2C failure "
          f"({len(after) - 60} strikes after it)")
    check(piano.log[-1][1] == "off" and not piano.on, "`off` sent after the I2C stop")
    check(any("I2C" in f for f in b.findings), "the I2C failure is reported as a finding")

    # Ctrl-C in the middle of a strike: the key is released and `off` confirmed.
    clock, piano, console, audio = make()

    class InterruptingClock(VirtualClock):
        calls = 0
        fired = False

        def sleep_until(self, t_ns):
            InterruptingClock.calls += 1
            if InterruptingClock.calls >= 40 and piano.on and not InterruptingClock.fired:
                InterruptingClock.fired = True       # Ctrl-C while a coil is energized
                raise KeyboardInterrupt
            super().sleep_until(t_ns)

    iclock = InterruptingClock(clock.t)
    console.clock = iclock
    console.link.clock = iclock
    audio.clock = iclock
    guard = ExitGuard(console, say=lambda s: None)
    os.makedirs(os.path.join(root, "ctrlc"))
    interrupted = False
    try:
        run_quiet(sim_args(tests="T1"), iclock, piano, console, audio, os.path.join(root, "ctrlc"))
    except KeyboardInterrupt:
        interrupted = True
    finally:
        confirmed = guard.release_all()
    check(interrupted and confirmed and not piano.on and piano.log[-1][1] == "off",
          f"Ctrl-C mid-strike: key released, `off` sent and confirmed "
          f"(interrupted {interrupted}, confirmed {confirmed}, on {list(piano.on)})")

    # A firmware update running: the piano refuses strikes; the bench stops.
    clock, piano, console, audio = make()
    orig = piano.handle

    def refusing(t, line):
        if line.startswith("rawnote ") and not line.endswith(" 0"):
            piano.log.append((t, line))
            return [f"> {line}", "  refused — updating firmware"]
        return orig(t, line)

    piano.handle = refusing
    os.makedirs(os.path.join(root, "update"))
    b = run_quiet(sim_args(tests="T1"), clock, piano, console, audio, os.path.join(root, "update"))
    check(b.stopped is not None and "firmware update" in b.stopped,
          f"a firmware-update refusal stops the bench ({b.stopped})")

    # Just-updated firmware (!ota=pending): refuses to start.
    clock, piano, console, audio = make()
    rows = piano._rows
    piano._rows = lambda: {**rows(), "!ota": "pending"}
    try:
        run_quiet(sim_args(tests="T1"), clock, piano, console, audio, root)
        check(False, "refuses to start while the firmware is unconfirmed")
    except BenchStop:
        check(not any(l.startswith("rawnote") for _, l in piano.log),
              "refuses to start while the firmware is unconfirmed (no strike sent)")

    # A microphone that cannot hear the piano: stops at T0.
    clock, piano, console, audio = make()
    for m in piano.models.values():
        m.top_db -= 60
    os.makedirs(os.path.join(root, "deaf"))
    b = run_quiet(sim_args(tests="T1"), clock, piano, console, audio, os.path.join(root, "deaf"))
    check(b.stopped is not None and "can't hear" in b.stopped,
          f"a deaf microphone stops the bench at T0 ({(b.stopped or '')[:50]}...)")
    check(len([e for e in piano.episodes]) <= 6, "  ...after at most a few preflight strikes")

    print(f"\n{check.n - len(check.failed)} of {check.n} checks passed. Outputs: {root}")
    if check.failed:
        print("FAILED:\n  " + "\n  ".join(check.failed))
        return 1
    print("SELFTEST PASS")
    return 0
