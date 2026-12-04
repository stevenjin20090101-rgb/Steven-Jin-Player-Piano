# ============================================================================
#  Player Piano - ESP32-S3 self-playing acoustic piano
#  Copyright (c) 2026 Steven Jin <stevenjin20090101@gmail.com>
#  Original author & creator: Steven Jin.
#  Licensed under the MIT License (see LICENSE). This copyright and attribution
#  notice MUST be preserved in all copies or substantial portions of the work.
#  Authorship provenance (Ed25519 fingerprint): eab16a502f679465  - see PROVENANCE.md
# ============================================================================
# Solenoid bench: the Mac's microphone.
#
# 48 kHz mono into a 60 s ring buffer. Each audio callback leaves an anchor
# (frame number, time.monotonic_ns() of its first sample, from PortAudio's
# ADC time), so any host timestamp - the serial write of a strike - maps to a
# frame. The map uses the median of the anchors near that time, which follows
# the slow drift between the audio clock and the host clock. What it cannot
# know is the microphone/driver latency PortAudio does not report: absolute
# delays carry an unknown constant of a few ms; differences are accurate.

from __future__ import annotations

import collections
import queue
import threading
import time
import wave
from typing import Optional

import numpy as np

from analysis import FS

RING_S = 60


class MicAudio:
    def __init__(self, device=None, fs: int = FS, keep_path: Optional[str] = None):
        import sounddevice as sd  # imported here so --simulate never needs it
        self._sd = sd
        self.fs = fs
        self.device = device
        self.ring = np.zeros(fs * RING_S, dtype=np.float32)
        self.total = 0                                     # frames written so far
        self.anchors = collections.deque(maxlen=4000)      # (frame, mono_ns)
        self.lock = threading.Lock()
        self.overflows = 0
        self.keep_path = keep_path
        self._wq: "queue.Queue[Optional[np.ndarray]]" = queue.Queue()
        self._writer: Optional[threading.Thread] = None
        self.stream = None

    def _callback(self, indata, frames, time_info, status):
        now = time.monotonic_ns()
        if status and status.input_overflow:
            self.overflows += 1
        adc = getattr(time_info, "inputBufferAdcTime", 0.0) or 0.0
        cur = getattr(time_info, "currentTime", 0.0) or 0.0
        if adc > 0 and cur > 0 and 0 <= cur - adc < 1.0:
            first_ns = now - int((cur - adc) * 1e9)
        else:
            first_ns = now - int(frames / self.fs * 1e9)
        x = indata[:, 0]
        with self.lock:
            i = self.total % len(self.ring)
            n1 = min(frames, len(self.ring) - i)
            self.ring[i:i + n1] = x[:n1]
            if n1 < frames:
                self.ring[:frames - n1] = x[n1:]
            self.anchors.append((self.total, first_ns))
            self.total += frames
        if self.keep_path:
            self._wq.put(x.copy())

    def _write_wav(self):
        with wave.open(self.keep_path, "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(self.fs)
            while True:
                x = self._wq.get()
                if x is None:
                    return
                w.writeframes((np.clip(x, -1, 1) * 32767).astype("<i2").tobytes())

    def start(self) -> None:
        if self.keep_path:
            self._writer = threading.Thread(target=self._write_wav, daemon=True)
            self._writer.start()
        self.stream = self._sd.InputStream(samplerate=self.fs, channels=1, dtype="float32",
                                           blocksize=256, latency="low", device=self.device,
                                           callback=self._callback)
        self.stream.start()

    def stop(self) -> None:
        if self.stream is not None:
            self.stream.stop()
            self.stream.close()
            self.stream = None
        if self._writer is not None:
            self._wq.put(None)
            self._writer.join(timeout=5)

    def _frame_of(self, t_ns: int) -> float:
        with self.lock:
            anchors = list(self.anchors)
        if not anchors:
            raise RuntimeError("no audio has arrived from the microphone")
        near = [a for a in anchors if abs(a[1] - t_ns) < 5e9] or anchors[-50:]
        offsets = sorted(a[1] - a[0] * 1e9 / self.fs for a in near)   # mono_ns of frame 0
        base = offsets[len(offsets) // 2]
        return (t_ns - base) * self.fs / 1e9

    def segment(self, t0_ns: int, t1_ns: int, timeout: float = 3.0) -> np.ndarray:
        """Samples from host time t0 to t1, waiting until they have arrived."""
        deadline = time.monotonic() + timeout + (t1_ns - time.monotonic_ns()) / 1e9
        while True:
            f1 = int(round(self._frame_of(t1_ns)))
            if self.total >= f1:
                break
            if time.monotonic() > deadline:
                raise RuntimeError("the microphone stopped delivering audio")
            time.sleep(0.01)
        f0 = int(round(self._frame_of(t0_ns)))
        n = f1 - f0
        with self.lock:
            if f0 < self.total - len(self.ring) or f0 < 0:
                raise RuntimeError("audio segment is older than the ring buffer")
            idx = (np.arange(f0, f1) % len(self.ring))
            return self.ring[idx].copy()
