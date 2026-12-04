# ============================================================================
#  Player Piano - ESP32-S3 self-playing acoustic piano
#  Copyright (c) 2026 Steven Jin <stevenjin20090101@gmail.com>
#  Original author & creator: Steven Jin.
#  Licensed under the MIT License (see LICENSE). This copyright and attribution
#  notice MUST be preserved in all copies or substantial portions of the work.
#  Authorship provenance (Ed25519 fingerprint): eab16a502f679465  - see PROVENANCE.md
# ============================================================================
# Solenoid bench: report.html from summary.json. Self-contained: inline CSS
# and SVG, no scripts, no network. Plain-language summary on top; charts and
# data tables below. Lines are coloured by register (three hues) and labelled
# with the key number; every point carries a hover title.

from __future__ import annotations

import html
from typing import Dict, List, Optional, Sequence, Tuple

REG_COLOR = {"bass": "#338ced", "middle": "#e76624", "treble": "#00a888"}
NAMES = ["C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"]


def note_name(k) -> str:
    k = int(k)
    return f"{NAMES[k % 12]}{k // 12 - 1}"


def register(k) -> str:
    k = int(k)
    return "bass" if k < 48 else ("middle" if k < 72 else "treble")


def esc(s) -> str:
    return html.escape(str(s))


def fmt(v, unit="", nd=1) -> str:
    if v is None:
        return "-"
    if isinstance(v, float):
        v = round(v, nd)
        if nd == 0:
            v = int(v)
    return f"{v}{unit}"


# ---- SVG line chart -------------------------------------------------------------

def line_chart(series: List[Tuple[str, str, List[Tuple[float, float]]]], xlabel: str, ylabel: str,
               w: int = 720, h: int = 300, xlog: bool = False) -> str:
    """series: (label, colour, [(x, y), ...]). One y axis."""
    pts = [p for _, _, ps in series for p in ps if p[1] is not None]
    if not pts:
        return '<p class="muted">No data.</p>'
    import math
    tx = (lambda v: math.log10(v)) if xlog else (lambda v: v)
    x0, x1 = min(tx(p[0]) for p in pts), max(tx(p[0]) for p in pts)
    y0, y1 = min(p[1] for p in pts), max(p[1] for p in pts)
    if x1 == x0:
        x1 += 1
    pad = max((y1 - y0) * 0.08, 0.5)
    y0, y1 = y0 - pad, y1 + pad
    L, R, T, Bm = 56, 72, 12, 40
    h = max(h, T + Bm + 11 * len(series) + 20)
    X = lambda v: L + (tx(v) - x0) / (x1 - x0) * (w - L - R)
    Y = lambda v: T + (y1 - v) / (y1 - y0) * (h - T - Bm)
    out = [f'<svg viewBox="0 0 {w} {h}" role="img" aria-label="{esc(ylabel)} against {esc(xlabel)}">']
    for i in range(5):
        yv = y0 + (y1 - y0) * i / 4
        out.append(f'<line class="grid" x1="{L}" x2="{w - R}" y1="{Y(yv):.1f}" y2="{Y(yv):.1f}"/>')
        out.append(f'<text class="tick" x="{L - 6}" y="{Y(yv) + 4:.1f}" text-anchor="end">{yv:.0f}</text>')
    if xlog:
        ticks = [v for v in (5, 10, 20, 50, 100, 200, 500, 1000) if x0 <= tx(v) <= x1]
    else:
        lo, hi = min(p[0] for p in pts), max(p[0] for p in pts)
        raw = (hi - lo) / 6 or 1
        mag = 10 ** math.floor(math.log10(raw))
        step = next(m * mag for m in (1, 2, 2.5, 5, 10) if m * mag >= raw)
        ticks = [v * step for v in range(math.ceil(lo / step), math.floor(hi / step) + 1)]
    for xv in ticks:
        out.append(f'<text class="tick" x="{X(xv):.1f}" y="{h - Bm + 16}" text-anchor="middle">{xv:g}</text>')
    out.append(f'<text class="axis" x="{(L + w - R) / 2}" y="{h - 6}" text-anchor="middle">{esc(xlabel)}</text>')
    out.append(f'<text class="axis" x="12" y="{T + (h - T - Bm) / 2}" text-anchor="middle" '
               f'transform="rotate(-90 12 {T + (h - T - Bm) / 2})">{esc(ylabel)}</text>')
    labels = []
    for label, color, ps in series:
        ps = [p for p in ps if p[1] is not None]
        if not ps:
            continue
        d = " ".join(f"{'M' if i == 0 else 'L'}{X(x):.1f},{Y(y):.1f}" for i, (x, y) in enumerate(ps))
        out.append(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="2" stroke-linejoin="round"/>')
        for x, y in ps:
            out.append(f'<circle cx="{X(x):.1f}" cy="{Y(y):.1f}" r="4" fill="{color}" class="pt">'
                       f'<title>{esc(label)}: {xlabel} {x:g}, {ylabel} {y:.1f}</title></circle>')
        lx, ly = ps[-1]
        labels.append([Y(ly) + 4, X(lx) + 7, label])
    # End labels, nudged apart so they never overlap (11 px apart).
    labels.sort()
    for i in range(1, len(labels)):
        labels[i][0] = max(labels[i][0], labels[i - 1][0] + 11)
    for y, x, label in labels:
        out.append(f'<text class="lbl" x="{x:.1f}" y="{y:.1f}">{esc(label)}</text>')
    out.append("</svg>")
    return "".join(out)


def bar_chart(bars: List[Tuple[str, Optional[float], str, str]], ylabel: str, w: int = 720,
              h: int = 240) -> str:
    """bars: (label, value, colour, hover). Baseline at 0."""
    vals = [b[1] for b in bars if b[1] is not None]
    if not vals:
        return '<p class="muted">No data.</p>'
    lo, hi = min(0.0, min(vals)), max(0.0, max(vals))
    if hi == lo:
        hi += 1
    L, R, T, Bm = 56, 12, 12, 40
    n = len(bars)
    bw = (w - L - R) / n
    Y = lambda v: T + (hi - v) / (hi - lo) * (h - T - Bm)
    out = [f'<svg viewBox="0 0 {w} {h}" role="img" aria-label="{esc(ylabel)}">']
    for i in range(5):
        yv = lo + (hi - lo) * i / 4
        out.append(f'<line class="grid" x1="{L}" x2="{w - R}" y1="{Y(yv):.1f}" y2="{Y(yv):.1f}"/>')
        out.append(f'<text class="tick" x="{L - 6}" y="{Y(yv) + 4:.1f}" text-anchor="end">{yv:.0f}</text>')
    out.append(f'<line class="base" x1="{L}" x2="{w - R}" y1="{Y(0):.1f}" y2="{Y(0):.1f}"/>')
    for i, (label, v, color, hover) in enumerate(bars):
        x = L + i * bw + 1
        if v is not None:
            y, y_end = sorted((Y(v), Y(0)))
            out.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{max(bw - 2, 1):.1f}" '
                       f'height="{max(y_end - y, 1):.1f}" rx="2" fill="{color}" class="pt">'
                       f'<title>{esc(hover)}</title></rect>')
        if n <= 24 or i % 6 == 0:
            out.append(f'<text class="tick" x="{x + bw / 2:.1f}" y="{h - Bm + 16}" '
                       f'text-anchor="middle">{esc(label)}</text>')
    out.append(f'<text class="axis" x="12" y="{T + (h - T - Bm) / 2}" text-anchor="middle" '
               f'transform="rotate(-90 12 {T + (h - T - Bm) / 2})">{esc(ylabel)}</text>')
    out.append("</svg>")
    return "".join(out)


def legend() -> str:
    return '<div class="legend">' + "".join(
        f'<span><i style="background:{c}"></i>{r}</span>' for r, c in REG_COLOR.items()) + "</div>"


def table(head: Sequence[str], rows: List[Sequence]) -> str:
    return ('<details><summary>Table view</summary><table><thead><tr>' +
            "".join(f"<th>{esc(h)}</th>" for h in head) + "</tr></thead><tbody>" +
            "".join("<tr>" + "".join(f"<td>{esc(fmt(c))}</td>" for c in r) + "</tr>" for r in rows) +
            "</tbody></table></details>")


# ---- the plain-language summary ------------------------------------------------

def headline(s: Dict) -> List[str]:
    R = s["results"]
    out = []
    t1 = {int(k): v for k, v in R.get("T1", {}).items() if v.get("floor") is not None}
    if t1:
        for reg in ("bass", "middle", "treble"):
            ks = [k for k in t1 if register(k) == reg]
            if not ks:
                continue
            soft = min(t1[k]["floor"] for k in ks)
            hard = max(t1[k]["floor"] for k in ks)
            rng = sorted(t1[k]["range_db"] for k in ks)
            out.append(f"<b>{reg.capitalize()}</b> ({len(ks)} keys): the softest force that still sounds "
                       f"every time is PWM {soft} to {hard}; from softest to loudest each key spans "
                       f"{rng[0]:.0f} to {rng[-1]:.0f} dB.")
        allr = sorted(v["range_db"] for v in t1.values())
        out.append(f"<b>Usable loudness range</b>: typically {allr[len(allr) // 2]:.0f} dB per key "
                   "(about 10 dB sounds twice as loud).")
        d = sorted(v["delay_soft_minus_hard_ms"] for v in t1.values() if v["delay_soft_minus_hard_ms"] is not None)
        if d:
            out.append(f"<b>Soft notes sound later</b> than hard ones by {d[0]:.0f} to {d[-1]:.0f} ms "
                       f"(typically {d[len(d) // 2]:.0f} ms). That is what timing compensation has to "
                       "make up.")
    ts = R.get("TS", {})
    if ts.get("keys"):
        out.append(f"<b>Strike delays for the firmware</b>: measured at every calibrated step on "
                   f"{len(ts['keys'])} keys; the slowest is {ts['lag_ms']} ms behind the fastest (that is the "
                   "lag `strikecomp` would add). They are in delays.json, ready for --write-delays.")
    t5 = [v["fastest_gap_ms"] for v in R.get("T5", {}).values() if v.get("fastest_gap_ms") is not None]
    if t5:
        out.append(f"<b>Fastest repeat</b>: a key can be struck again cleanly after a gap of "
                   f"{min(t5)} to {max(t5)} ms with the key up (median {sorted(t5)[len(t5) // 2]} ms).")
    t7 = [v["lowest_hold_pwm"] for v in R.get("T7", {}).values() if v.get("lowest_hold_pwm") is not None]
    if t7:
        out.append(f"<b>Holding a key down</b> needs only PWM {min(t7)} to {max(t7)} after the strike, "
                   "far less current than the strike itself.")
    t8 = R.get("T8", {}).get("mean_sag_db", {})
    for lvl, d in t8.items():
        if d:
            big = max(d, key=lambda n: int(n))
            out.append(f"<b>Chords at {'full force' if lvl == 'full' else 'middle force'}</b>: in a "
                       f"{big}-note chord each note is {d[big]:+.1f} dB against playing it alone.")
    t9 = R.get("T9", {})
    if t9.get("last_minus_first_db") is not None:
        out.append(f"<b>Heat drift</b>: after {len(t9['points'])} quick strikes the note changed by "
                   f"{t9['last_minus_first_db']:+.1f} dB.")
    c = s.get("counters") or []
    if c:
        f0, f1 = c[0]["i2cfails"], c[-1]["i2cfails"]
        t0, t1_ = c[0]["trips"], c[-1]["trips"]
        ok = f1 == f0 and t1_ == t0
        out.append(f"<b>I2C errors</b>: {'none during the run' if ok else f'{f1 - f0} new'}"
                   f"{'' if t1_ == t0 else f', {t1_ - t0} hold-watchdog trips'}.")
    return out


# ---- the page -----------------------------------------------------------------

CSS = """
:root{color-scheme:dark;--bg:#191919;--ink:#efefef;--muted:#9c9c9c;--line:#333;--amber:#f2a600}
body{background:var(--bg);color:var(--ink);font:15px/1.5 -apple-system,system-ui,sans-serif;margin:0}
main{max-width:820px;margin:0 auto;padding:28px 20px 60px}
h1{font-size:24px;margin:0 0 4px}h2{font-size:18px;margin:36px 0 6px;border-top:1px solid var(--line);padding-top:18px}
p,li{color:var(--ink)} .muted{color:var(--muted)} ul.sum li{margin:6px 0}
.attn{border-left:3px solid var(--amber);padding:8px 12px;background:#2a2410;margin:12px 0}
svg{width:100%;height:auto;margin:6px 0} .grid{stroke:#2c2c2c} .base{stroke:#666}
.tick{fill:var(--muted);font-size:11px} .axis{fill:var(--muted);font-size:12px} .lbl{fill:var(--ink);font-size:11px}
.pt:hover{stroke:var(--ink);stroke-width:2}
.legend span{margin-right:16px;color:var(--muted);font-size:13px} .legend i{display:inline-block;width:10px;height:10px;border-radius:2px;margin-right:6px}
table{border-collapse:collapse;font-size:12px;margin:8px 0} td,th{border-bottom:1px solid var(--line);padding:3px 8px;text-align:right}
summary{cursor:pointer;color:var(--muted);font-size:13px}
table.wts td,table.wts th{text-align:left;vertical-align:top;font-size:13px;padding:6px 8px}
table.wts td:last-child{color:var(--muted)} .attnrow{background:#2a2410} .attnrow b{color:var(--amber)}
"""


def render(s: Dict) -> str:
    R = s["results"]
    T0 = R.get("T0", {})
    sim = bool((s.get("args") or {}).get("simulated"))
    h = [f"<!DOCTYPE html><html lang='en'><head><meta charset='utf-8'><title>Solenoid bench report</title>"
         f"<style>{CSS}</style></head><body><main>"]
    h.append("<h1>What the piano's solenoids can do</h1>")
    h.append(f"<p class='muted'>Firmware {esc(T0.get('fw'))}, boards {esc(T0.get('boards'))}, "
             f"{esc(T0.get('profile'))} profile, {s['strikes']} strikes in {s['duration_s'] / 60:.1f} min.</p>")
    if sim:
        h.append("<div class='attn'>SIMULATION: these numbers come from the bench's built-in fake piano, "
                 "not the real one.</div>")
    for f in s.get("findings", []):
        h.append(f"<div class='attn'>{esc(f)}</div>")
    wts = s.get("what_to_set") or {}
    if wts:
        names = {"gap": ("gap", " ms"), "holdpwm": ("holdpwm", ""), "holdafter": ("holdafter", " ms"),
                 "soft_notes": ("Soft notes", ""), "i2c": ("I2C bus", "")}
        h.append("<h2>What to set</h2><p class='muted'>Recommendations only: the bench changed no setting. "
                 "Each comes with the numbers behind it.</p><table class='wts'>")
        for key, (label, unit) in names.items():
            if key in wts:
                cls = " class='attnrow'" if key == "i2c" and wts[key]["value"] != "steady" else ""
                h.append(f"<tr{cls}><th>{esc(label)}</th><td><b>{esc(wts[key]['value'])}{unit}</b></td>"
                         f"<td>{esc(wts[key]['why'])}</td></tr>")
        h.append("</table>")
    h.append("<h2>In short</h2><ul class='sum'>" + "".join(f"<li>{x}</li>" for x in headline(s)) + "</ul>")
    h.append("<p class='muted'>PWM is the force setting, 0 to 4096 (4096 = full power). Loudness is in dB "
             "as the microphone heard each key's own pitch; only differences mean anything. "
             + esc(s["notes"][0]) + "</p>")

    t1 = {int(k): v for k, v in R.get("T1", {}).items()}
    if t1:
        h.append("<h2>T1 Loudness against force</h2><p>Each key from its softest reliable strike up to "
                 "full force. Where a line goes flat, more force adds no loudness.</p>")
        keys = sorted(t1)
        if len(keys) <= 14:
            h.append(legend())
            h.append(line_chart([(note_name(k), REG_COLOR[register(k)],
                                  [(c["pwm"], c["level_db"]) for c in t1[k]["curve"] if c["level_db"] is not None])
                                 for k in keys], "PWM", "level, dB"))
        h.append("<p class='muted'>Softest reliable force (floor) per key:</p>")
        h.append(bar_chart([(note_name(k) if len(keys) <= 24 else str(k), t1[k].get("floor"),
                             REG_COLOR[register(k)], f"{note_name(k)} ({k}): floor PWM {t1[k].get('floor')}")
                            for k in keys], "floor PWM"))
        h.append(bar_chart([(note_name(k) if len(keys) <= 24 else str(k), t1[k].get("range_db"),
                             REG_COLOR[register(k)], f"{note_name(k)} ({k}): range {t1[k].get('range_db')} dB")
                            for k in keys], "range, dB"))
        h.append(table(["key", "note", "floor", "top", "range dB", "delay soft ms", "delay hard ms"],
                       [[k, note_name(k), t1[k].get("floor"), t1[k].get("top"), t1[k].get("range_db"),
                         t1[k].get("delay_floor_ms"), t1[k].get("delay_top_ms")] for k in keys]))
        h.append("<h2>T2 Strike delay</h2><p>Time from the command to the sound. Soft strikes take "
                 "longer because the hammer travels slower.</p>")
        if len(keys) <= 14:
            h.append(legend())
            h.append(line_chart([(note_name(k), REG_COLOR[register(k)],
                                  [(c["pwm"], c["onset_ms"]) for c in t1[k]["curve"] if c["onset_ms"] is not None
                                   and c["pwm"] >= (t1[k].get("floor") or 0)])
                                 for k in keys], "PWM", "delay, ms"))
        h.append(bar_chart([(note_name(k) if len(keys) <= 24 else str(k), t1[k].get("delay_soft_minus_hard_ms"),
                             REG_COLOR[register(k)],
                             f"{note_name(k)}: soft {t1[k].get('delay_floor_ms')} ms, hard {t1[k].get('delay_top_ms')} ms")
                            for k in keys], "soft minus hard, ms"))
        h.append(table(["key", "ms per 1000 PWM", "ms per dB", "fit r2"],
                       [[k, (t1[k].get("delay_fit") or {}).get("per_1000_pwm", {}) and
                         round(t1[k]["delay_fit"]["per_1000_pwm"]["slope"], 2),
                         (t1[k].get("delay_fit") or {}).get("per_db") and
                         round(t1[k]["delay_fit"]["per_db"]["slope"], 2),
                         (t1[k].get("delay_fit") or {}).get("per_1000_pwm") and
                         t1[k]["delay_fit"]["per_1000_pwm"]["r2"]] for k in keys]))

    ts = R.get("TS", {})
    if ts.get("keys"):
        tk = {int(k): v for k, v in ts["keys"].items()}
        h.append(f"<h2>TS Strike delay at the calibrated steps</h2><p>Each key's delay at each loudness step "
                 f"from the tablet's calibration, after removing the {ts['offset_ms']:.0f} ms every key shares. "
                 f"<b>Lag: {ts['lag_ms']} ms</b> (the slowest step). With <code>strikecomp 1</code> the firmware "
                 f"holds every note back by the lag minus its own delay, so notes sent together land together. "
                 f"These rows are in delays.json; write them with <code>--write-delays</code>.</p>")
        h.append('<div class="legend"><span><i style="background:#338ced"></i>softest step</span>'
                 '<span><i style="background:#e76624"></i>loudest step</span></div>')
        h.append(line_chart([("softest", "#338ced", [(k, v["delays"][0]) for k, v in sorted(tk.items())]),
                             ("loudest", "#e76624", [(k, v["delays"][-1]) for k, v in sorted(tk.items())])],
                            "key (MIDI)", "delay, ms"))
        if ts.get("flagged"):
            h.append(f"<p class='muted'>Slower at a harder step by more than 10 ms (smoothed): {esc(ts['flagged'])}</p>")
        if ts.get("uncalibrated"):
            h.append(f"<p class='muted'>No steptable row on the piano (not measured): {esc(ts['uncalibrated'])}</p>")
        if ts.get("no_row"):
            h.append("<p class='muted'>No row: " + "; ".join(f"{k}: {esc(v)}" for k, v in ts["no_row"].items()) + "</p>")
        h.append(table(["key", "PWMs", "delays ms", "raw ms"],
                       [[k, " ".join(map(str, v["pwms"])), " ".join(map(str, v["delays"])),
                         " ".join(map(str, v["raw_ms"]))] for k, v in sorted(tk.items())]))

    t3 = R.get("T3", {})
    if t3:
        h.append("<h2>T3 Repeatability</h2><p>Six strikes at the same setting: how much loudness and "
                 "timing wander (standard deviation).</p>")
        rows = []
        for k, by in sorted(t3.items(), key=lambda kv: int(kv[0])):
            rows.append([k, note_name(k)] + [x for v in by.values() for x in (v["level_sd_db"], v["onset_sd_ms"])])
        h.append(table(["key", "note", "soft dB", "soft ms", "mid dB", "mid ms", "top dB", "top ms"], rows)
                 .replace("<details>", "<details open>"))

    t4 = {int(k): v for k, v in R.get("T4", {}).items()}
    if t4:
        h.append("<h2>T4 Pulse length instead of PWM</h2><p>Full power for a short time, no PWM switching. "
                 "If this gives a similar range with less spread, it is a quieter way (electrically) to "
                 "play softly.</p>")
        if len(t4) <= 14:
            h.append(legend())
            h.append(line_chart([(note_name(k), REG_COLOR[register(k)],
                                  [(c["length_ms"], c["level_db"]) for c in t4[k]["curve"] if c["level_db"] is not None])
                                 for k in sorted(t4)], "pulse length, ms", "level, dB", xlog=True))
        h.append(table(["key", "shortest ms", "range dB", "PWM range dB", "soft spread dB", "PWM soft spread dB"],
                       [[k, v["shortest_ms"], v["range_db"], v["pwm_range_db"], v["soft_spread_db"],
                         v["pwm_soft_spread_db"]] for k, v in sorted(t4.items())]).replace("<details>", "<details open>"))

    t5 = {int(k): v for k, v in R.get("T5", {}).items()}
    if t5:
        h.append("<h2>T5 Repetition</h2><p>Two 60 ms strikes of one key with a shorter and shorter gap. "
                 "Bars: the smallest gap where the second strike is within 3 dB of the first.</p>")
        h.append(bar_chart([(note_name(k), v["fastest_gap_ms"], REG_COLOR[register(k)],
                             f"{note_name(k)}: {v['fastest_gap_ms']} ms gap, {v['repeats_per_s']} strikes/s")
                            for k, v in sorted(t5.items())], "smallest clean gap, ms"))
        if any(v.get("undamped") for v in t5.values()):
            h.append("<p class='muted'>Keys 89 and up have no dampers: the first note rings on through "
                     "the second strike, so their numbers here are rough.</p>")

    t7 = {int(k): v for k, v in R.get("T7", {}).items()}
    if t7:
        h.append("<h2>T7 Hold force</h2><p>Strike at full for 40 ms, then hold with less. The key stayed "
                 "down if the note still sounded like a held note at 600 ms.</p>")
        h.append(bar_chart([(note_name(k), v["lowest_hold_pwm"], REG_COLOR[register(k)],
                             f"{note_name(k)}: lowest holding PWM {v['lowest_hold_pwm']}")
                            for k, v in sorted(t7.items())], "lowest holding PWM"))

    t8 = R.get("T8", {})
    if t8.get("mean_sag_db"):
        h.append(f"<h2>T8 Chord sag</h2><p>Chords of 2 to 10 neighbouring keys ({t8['notes'][0]} to "
                 f"{t8['notes'][-1]}), each note against the same note played alone. Below zero: the "
                 "power supply sags when many coils pull at once.</p>")
        series = []
        for lvl, color in (("mid", "#338ced"), ("full", "#e76624")):
            d = t8["mean_sag_db"].get(lvl, {})
            name = f"PWM {t8['mid_pwm']}" if lvl == "mid" else "full force"
            series.append((name, color, [(int(n), v) for n, v in d.items()]))
        h.append('<div class="legend">' + "".join(f'<span><i style="background:{c}"></i>{esc(n)}</span>'
                                                 for n, c, _ in series) + "</div>")
        h.append(line_chart(series, "notes in the chord", "level against solo, dB"))

    t9 = R.get("T9", {})
    if t9.get("points"):
        h.append(f"<h2>T9 Heat drift</h2><p>{len(t9['points'])} strikes of {note_name(t9['key'])} at PWM "
                 f"{t9['pwm']}. Trend {fmt(t9['trend_db_per_min'], ' dB per minute', 2)}.</p>")
        h.append(line_chart([(note_name(t9["key"]), "#338ced",
                              [(p["t_s"], p["level_db"]) for p in t9["points"]])], "seconds", "level, dB"))

    if s.get("skipped"):
        h.append("<h2>Keys skipped</h2><ul>" + "".join(
            f"<li>{esc(k)} ({note_name(k)}): {esc(v)}</li>" for k, v in s["skipped"].items()) + "</ul>")
    h.append("<h2>About these numbers</h2><ul class='muted'>" +
             "".join(f"<li>{esc(n)}</li>" for n in s["notes"]) +
             "<li>Every strike is in raw.jsonl; the per-key results are in summary.json.</li></ul>")
    h.append("</main></body></html>")
    return "".join(h)
