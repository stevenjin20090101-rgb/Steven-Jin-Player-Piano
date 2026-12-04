# ============================================================================
#  Player Piano - ESP32-S3 self-playing acoustic piano
#  Copyright (c) 2026 Steven Jin <stevenjin20090101@gmail.com>
#  Original author & creator: Steven Jin.
#  Licensed under the MIT License (see LICENSE). This copyright and attribution
#  notice MUST be preserved in all copies or substantial portions of the work.
#  Authorship provenance (Ed25519 fingerprint): eab16a502f679465  - see PROVENANCE.md
# ============================================================================
# Solenoid bench: the sound analysis. Pure numpy, no audio device.
#
# Every measurement is differential: the key's own pitch band right after the
# strike against the same band in the 200 ms before it, so background music in
# the room cancels out unless it happens to sit in that band (then the
# baseline is unstable and the bench retries).
#
# Two band sets per key, both built from its harmonics (1 and 2; 2, 3 and 4
# below MIDI 48, whose fundamentals small microphones barely hear):
#   narrow: Gaussian, sigma 0.25 semitone (at least 8 Hz) around each
#           harmonic. Selective: decides "it sounded" and gives the level.
#   medium: Gaussian, sigma at least 40 Hz. It smears time by only about
#           4 ms, so it gives the onset time (the narrow band smears ~20 ms).

from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence

import numpy as np

FS = 48000
HOP_MS = 1.0                  # envelope sample spacing
NARROW_SEMITONES = 0.25      # Gaussian sigma: neighbouring keys sit 2 sigma or more away
NARROW_MIN_HZ = 8.0           # sigma 8 Hz = about 20 ms of time smear
MEDIUM_MIN_HZ = 40.0          # sigma 40 Hz = about 4 ms of time smear
NARROW_SMOOTH_MS = 10.0
MEDIUM_SMOOTH_MS = 4.0
BASELINE_MS = 200.0           # pre-strike baseline window...
BASELINE_END_MS = -50.0       # ...ending 50 ms before the command: the narrow band's
                              # smear reaches back ~3 sigma (60 ms) from an onset 15+ ms in
ONSET_RISE_DB = 10.0          # onset: band rises this much over its baseline...
ONSET_FROM_PEAK_DB = 20.0     # ...and is within this much of its peak (timing band)
ONSET_HOLD_MS = 15.0          # ...and stays there this long
PEAK_MS = 120.0               # level: the peak in this window after onset
SEARCH_MS = 300.0             # look for the onset up to this long after the command
UNSTABLE_SPREAD_DB = 6.0      # baseline 50 ms blocks spread more than this: unstable
PRE_MS = 400.0                # audio kept before the command for each analysis


def f0(midi: int) -> float:
    return 440.0 * 2.0 ** ((midi - 69) / 12.0)


def harmonics(midi: int) -> Sequence[int]:
    return (2, 3, 4) if midi < 48 else (1, 2)


def _band_mask(freqs: np.ndarray, midi: int, kind: str) -> np.ndarray:
    """Gaussian bands: a Gaussian in frequency is a Gaussian in time, with no
    side lobes, so a strike does not leak backwards into its own baseline."""
    mask = np.zeros_like(freqs)
    for h in harmonics(midi):
        fc = h * f0(midi)
        if kind == "narrow":
            sigma = max(fc * (2 ** (NARROW_SEMITONES / 12) - 1), NARROW_MIN_HZ)
        else:
            sigma = max(fc * (2 ** (0.5 / 12) - 1), MEDIUM_MIN_HZ)
        mask = np.maximum(mask, np.exp(-0.5 * ((freqs - fc) / sigma) ** 2))
    return mask


def band_envelope(x: np.ndarray, midi: int, kind: str, fs: int = FS) -> np.ndarray:
    """Energy envelope of the key's band in dB, one value per HOP_MS,
    each value the mean power of a short window centred on that instant."""
    n = len(x)
    nfft = 2 * n                       # zero-padded: no wrap-around from the segment's end
    spec = np.fft.rfft(x.astype(np.float64), nfft)
    freqs = np.fft.rfftfreq(nfft, 1.0 / fs)
    y = np.fft.irfft(spec * _band_mask(freqs, midi, kind), nfft)[:n]
    smooth_ms = NARROW_SMOOTH_MS if kind == "narrow" else MEDIUM_SMOOTH_MS
    w = max(1, int(fs * smooth_ms / 1000.0))
    c = np.concatenate(([0.0], np.cumsum(y * y)))
    hop = int(fs * HOP_MS / 1000.0)
    centres = np.arange(0, n, hop)
    lo = np.clip(centres - w // 2, 0, n)
    hi = np.clip(centres + w // 2 + 1, 0, n)
    power = (c[hi] - c[lo]) / np.maximum(hi - lo, 1)
    return 10.0 * np.log10(power + 1e-20)


class Envelopes:
    """Both envelopes of one audio segment, on a time axis in ms relative to
    the command (t = 0 is the serial write of the strike)."""

    def __init__(self, seg: np.ndarray, seg_t0_ns: int, t_cmd_ns: int, midi: int, fs: int = FS):
        self.midi = midi
        self.narrow = band_envelope(seg, midi, "narrow", fs)
        self.medium = band_envelope(seg, midi, "medium", fs)
        offset_ms = (t_cmd_ns - seg_t0_ns) / 1e6
        self.t = np.arange(len(self.narrow)) * HOP_MS - offset_ms

    def idx(self, t_ms: float) -> int:
        return int(np.clip(np.searchsorted(self.t, t_ms), 0, len(self.t) - 1))

    def mean_db(self, env: np.ndarray, t0: float, t1: float) -> float:
        a, b = self.idx(t0), max(self.idx(t1), self.idx(t0) + 1)
        return float(10.0 * np.log10(np.mean(10.0 ** (env[a:b] / 10.0)) + 1e-20))

    def max_db(self, env: np.ndarray, t0: float, t1: float) -> float:
        a, b = self.idx(t0), max(self.idx(t1), self.idx(t0) + 1)
        return float(np.max(env[a:b]))

    def baseline(self, env: np.ndarray, end_ms: float = BASELINE_END_MS):
        """Mean over the 200 ms up to `end_ms`, and the spread of its four
        50 ms blocks (how steady the room was in this band)."""
        blocks = [self.mean_db(env, end_ms - BASELINE_MS + 50 * i, end_ms - BASELINE_MS + 50 * (i + 1))
                  for i in range(4)]
        return self.mean_db(env, end_ms - BASELINE_MS, end_ms), max(blocks) - min(blocks)

    def crossing(self, env: np.ndarray, threshold: float, t0: float, t1: float,
                 hold_ms: float = ONSET_HOLD_MS) -> Optional[float]:
        """First time in [t0, t1] the envelope reaches `threshold` and stays
        there for `hold_ms`."""
        a, b = self.idx(t0), self.idx(t1)
        hold = max(1, int(hold_ms / HOP_MS))
        above = env >= threshold
        for i in range(a, b + 1):
            if i + hold <= len(env) and above[i:i + hold].all():
                return float(self.t[i])
        return None


def analyze_strike(env: Envelopes, search_ms: float = SEARCH_MS, peak_ms: float = PEAK_MS,
                   peak_end_ms: Optional[float] = None) -> Dict:
    """One strike: baseline, did it sound, onset delay, level.

    Onset: the narrow band rises 10 dB over its baseline and stays (that is
    the "it sounded" decision); the time comes from the medium band crossing
    its own baseline + 10 dB near there (falls back to the narrow crossing
    when the medium band is too noisy to cross)."""
    base_n, spread_n = env.baseline(env.narrow)
    base_m, spread_m = env.baseline(env.medium)
    out = {
        "baseline_db": round(base_n, 2),
        "baseline_spread_db": round(spread_n, 2),
        "stable": spread_n <= UNSTABLE_SPREAD_DB,
        "sounded": False,
        "onset_ms": None,
        "onset_source": None,
        "level_db": None,
        "rise_db": None,
    }
    t_n = env.crossing(env.narrow, base_n + ONSET_RISE_DB, 0.0, search_ms)
    if t_n is None:
        out["level_db"] = round(env.max_db(env.narrow, 0.0, search_ms), 2)
        out["rise_db"] = round(out["level_db"] - base_n, 2)
        return out
    # The narrow band's Gaussian smear makes it cross early on a big rise (up
    # to ~2 sigma = 40 ms), so look for the medium crossing well after it too.
    # The threshold is also at most 20 dB under the medium band's peak: the
    # band's ~4 ms smear would otherwise make a loud strike cross its
    # baseline + 10 dB many ms before a soft one does.
    peak_m = env.max_db(env.medium, t_n - 30.0, t_n + 150.0)
    t_m = env.crossing(env.medium, max(base_m + ONSET_RISE_DB, peak_m - ONSET_FROM_PEAK_DB),
                       max(0.0, t_n - 30.0), t_n + 90.0, hold_ms=8.0)
    onset = t_m if t_m is not None else t_n
    end = onset + peak_ms if peak_end_ms is None else min(onset + peak_ms, peak_end_ms)
    level = env.max_db(env.narrow, onset - 10.0, max(end, onset + 5.0))
    # Without a medium crossing the time is too smeared to use as a delay.
    out.update(sounded=True, onset_ms=round(t_m, 2) if t_m is not None else None,
               onset_coarse_ms=round(t_n, 2),
               onset_source="medium" if t_m is not None else "narrow (no delay)",
               level_db=round(level, 2), rise_db=round(level - base_n, 2))
    return out


def analyze_second_strike(env: Envelopes, t2_ms: float, onset1_ms: Optional[float],
                          level1: Optional[float], base_db: float,
                          ref: Optional[np.ndarray]) -> Dict:
    """The second of two strikes (T5). A re-strike of a still-sounding string
    shows no clear new rise, so it is judged against `ref`: the same key's
    narrow envelope after a single 60 ms strike (1 ms steps from the command).
    The second strike sounded if, 30..120 ms after its expected onset, the
    band is 3 dB or more above that lone strike's tail; with no reference, if
    it shows a fresh rise of 3 dB. Its level is the peak from its expected
    onset on."""
    d = onset1_ms if onset1_ms is not None else 25.0
    w0, w1 = t2_ms + d - 5.0, t2_ms + d + 120.0
    ia, ib = env.idx(w0), env.idx(w1)
    if ib <= ia:
        return {"sounded2": False, "level2_db": None, "rise2_db": None, "drop_db": None, "excess2_db": None}
    seg = env.narrow[ia:ib]
    ip = int(np.argmax(seg))
    peak = float(seg[ip])
    trough = float(np.min(env.narrow[env.idx(t2_ms):ia + ip + 1]))
    excess = None
    if ref is not None:
        t_a, t_b = int(t2_ms + d + 30), int(t2_ms + d + 120)
        if t_b <= len(ref):
            mine = env.mean_db(env.narrow, t_a, t_b)
            theirs = float(10 * np.log10(np.mean(10 ** (ref[t_a:t_b] / 10)) + 1e-20))
            excess = round(mine - theirs, 2)
    # With a reference (damped keys) its tail decides; without one (keys with
    # no damper ring on, so their lone tail says little) a fresh 3 dB rise.
    if excess is not None:
        sounded = peak >= base_db + ONSET_RISE_DB and excess >= 3.0
    else:
        sounded = peak >= base_db + ONSET_RISE_DB and peak - trough >= 3.0
    drop = None if level1 is None else round(level1 - peak, 2)
    return {"sounded2": bool(sounded), "level2_db": round(peak, 2), "rise2_db": round(peak - trough, 2),
            "excess2_db": excess, "peak2_ms": round(float(env.t[ia + ip]), 2), "drop_db": drop}


def envelope_from_command(env: Envelopes, ms: int) -> np.ndarray:
    """The narrow envelope from the command on, 1 ms steps, `ms` long."""
    i0 = env.idx(0.0)
    return env.narrow[i0:i0 + ms].copy()


# ---- small statistics helpers (used by the bench and the report) ----------

def median(xs: Sequence[float]) -> Optional[float]:
    xs = [x for x in xs if x is not None]
    return float(np.median(xs)) if xs else None


def linfit(xs: Sequence[float], ys: Sequence[float]) -> Optional[Dict]:
    pts = [(x, y) for x, y in zip(xs, ys) if x is not None and y is not None]
    if len(pts) < 2 or len({p[0] for p in pts}) < 2:
        return None
    x = np.array([p[0] for p in pts], float)
    y = np.array([p[1] for p in pts], float)
    slope, icept = np.polyfit(x, y, 1)
    pred = slope * x + icept
    ss_res = float(np.sum((y - pred) ** 2))
    ss_tot = float(np.sum((y - y.mean()) ** 2))
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else 1.0
    return {"slope": float(slope), "intercept": float(icept), "r2": round(r2, 3), "n": len(pts)}


def rms_dbfs(x: np.ndarray) -> float:
    return 20.0 * math.log10(float(np.sqrt(np.mean(np.square(x, dtype=np.float64)))) + 1e-12)
