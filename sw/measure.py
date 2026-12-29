# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
"""Shared DSP engine, controls, trace persistence, and measurements for sScope."""

from dataclasses import dataclass, replace
from functools import lru_cache
import math

import numpy as np


VALID_VIEWS = ("spectrum", "scope", "xy", "network")
VALID_RUN_MODES = ("run", "stop", "single")
VALID_TRIG_MODES = ("auto", "normal", "single")
VALID_EDGES = ("rising", "falling", "either", "free")
VALID_SPANS = (64, 128, 256, 512, 1024, 2048, 4096, 8192, 16384, 32768, 65536)
VALID_GAINS = (1, 2, 4, 8, 16, 32, 64)
VALID_FLOORS = (-60, -90, -120, -150)
VALID_AVGS = (1, 2, 4, 8, 16, 32, 64)
VALID_FFT_SIZES = (4096, 8192, 16384, 32768, 65536)
VALID_WINDOWS = ("hann", "blackman_harris", "flat_top", "kaiser", "rect")
VALID_DB_DIVS = (5, 10, 15, 20)
VALID_DISPLAY_HZ = (2, 5, 15, 30, 60)
VALID_MATH = ("off", "ch1-ch2", "ch1+ch2", "ch1*ch2")
VALID_NZ = (1, 2, 3, 4)
GRID_VDIVS = 8
GRID_HDIVS = 10


def _is_int(v):
    return type(v) is int


def _is_num(v):
    return type(v) in (int, float) and math.isfinite(v)


@dataclass(frozen=True)
class Controls:
    view: str = "spectrum"
    # Active/selected channel (0..3) and per-channel enable mask (default CH1)
    channel: int = 0
    channels: tuple = (True, False, False, False)
    # Trigger & horizontal timebase (Scope)
    trig_src: int | None = None
    trig_mode: str = "auto"
    edge: str = "rising"
    level: float = 0.0
    holdoff: int = 0
    span: int = 512
    h_pos: float = 0.0
    # Vertical scales & offsets (per-channel + legacy active gain)
    gain: int = 1
    ch_gains: tuple = (1, 1, 1, 1)
    ch_offsets: tuple = (0.0, 0.0, 0.0, 0.0)
    # Acquisition & composable per-channel trace layers (max_hold/min_hold alias active ch)
    run_mode: str = "run"
    hold: bool = False
    display_hz: int = 30
    avg_count: int = 1
    max_hold: bool = False
    min_hold: bool = False
    ch_live: tuple = (True, True, True, True)
    ch_max_hold: tuple | None = None
    ch_min_hold: tuple | None = None
    ch_freeze: tuple = (False, False, False, False)
    ch_avg_on: tuple | None = None
    envelope_mode: bool = False
    math: str = "off"
    xy_pair: tuple = (0, 1)
    # Spectrum analyzer controls (16K default = 300 kHz RBW at 4.9152 GS/s, fast on ARM)
    fft_size: int = 16384
    window: str = "hann"
    left: float = 0.0
    right: float = 1.0
    ref_db: float = 0.0
    db_div: int = 15
    floor: int = -120
    nz: int = 1
    waterfall: bool = False
    peaks_on: bool = True
    marker_a: float | None = None
    marker_b: float | None = None
    # Interactive cursors (normalized 0..1 along plot axes)
    cursors: bool = False
    cx1: float = 0.25
    cx2: float = 0.75
    cy1: float = 0.25
    cy2: float = 0.75

    def __post_init__(self):
        # Coerce JSON lists to immutable tuples and resolve default trig_src.
        if isinstance(self.channels, list):
            object.__setattr__(self, "channels", tuple(self.channels))
        if isinstance(self.ch_gains, list):
            object.__setattr__(self, "ch_gains", tuple(self.ch_gains))
        if isinstance(self.ch_offsets, list):
            object.__setattr__(self, "ch_offsets", tuple(float(v) for v in self.ch_offsets))
        if isinstance(self.xy_pair, list):
            object.__setattr__(self, "xy_pair", tuple(self.xy_pair))
        if isinstance(self.ch_live, list):
            object.__setattr__(self, "ch_live", tuple(self.ch_live))
        if isinstance(self.ch_max_hold, list):
            object.__setattr__(self, "ch_max_hold", tuple(self.ch_max_hold))
        if isinstance(self.ch_min_hold, list):
            object.__setattr__(self, "ch_min_hold", tuple(self.ch_min_hold))
        if isinstance(self.ch_freeze, list):
            object.__setattr__(self, "ch_freeze", tuple(self.ch_freeze))
        if isinstance(self.ch_avg_on, list):
            object.__setattr__(self, "ch_avg_on", tuple(self.ch_avg_on))
        if self.trig_src is None:
            object.__setattr__(self, "trig_src", self.channel)
        if _is_int(self.ref_db):
            object.__setattr__(self, "ref_db", float(self.ref_db))
        # Resolve per-channel max/min hold & average overlay <-> legacy aliases cleanly
        if self.ch_max_hold is None:
            v = [False, False, False, False]
            if _is_int(self.channel) and self.channel in range(4) and type(self.max_hold) is bool:
                v[self.channel] = self.max_hold
            object.__setattr__(self, "ch_max_hold", tuple(v))
        elif (type(self.ch_max_hold) is tuple and len(self.ch_max_hold) == 4
              and all(type(x) is bool for x in self.ch_max_hold)
              and _is_int(self.channel) and self.channel in range(4)):
            object.__setattr__(self, "max_hold", self.ch_max_hold[self.channel])
        if self.ch_min_hold is None:
            v = [False, False, False, False]
            if _is_int(self.channel) and self.channel in range(4) and type(self.min_hold) is bool:
                v[self.channel] = self.min_hold
            object.__setattr__(self, "ch_min_hold", tuple(v))
        elif (type(self.ch_min_hold) is tuple and len(self.ch_min_hold) == 4
              and all(type(x) is bool for x in self.ch_min_hold)
              and _is_int(self.channel) and self.channel in range(4)):
            object.__setattr__(self, "min_hold", self.ch_min_hold[self.channel])
        if self.ch_avg_on is None:
            if (_is_int(self.avg_count) and self.avg_count > 1
                    and type(self.channels) is tuple and len(self.channels) == 4
                    and all(type(x) is bool for x in self.channels)):
                object.__setattr__(self, "ch_avg_on", self.channels)
            else:
                object.__setattr__(self, "ch_avg_on", (False, False, False, False))

        if (self.view not in VALID_VIEWS
                or self.run_mode not in VALID_RUN_MODES
                or self.trig_mode not in VALID_TRIG_MODES
                or self.edge not in VALID_EDGES
                or self.window not in VALID_WINDOWS
                or self.math not in VALID_MATH
                or any(type(v) is not bool for v in (
                    self.hold, self.max_hold, self.min_hold, self.envelope_mode,
                    self.waterfall, self.peaks_on, self.cursors))
                or any(not _is_int(v) for v in (
                    self.channel, self.trig_src, self.holdoff, self.span, self.gain,
                    self.display_hz, self.avg_count, self.fft_size, self.db_div, self.floor, self.nz))
                or self.channel not in range(4)
                or self.trig_src not in range(4)
                or not 0 <= self.holdoff <= 32768
                or self.span not in VALID_SPANS
                or self.gain not in VALID_GAINS
                or self.display_hz not in VALID_DISPLAY_HZ
                or self.avg_count not in VALID_AVGS
                or self.fft_size not in VALID_FFT_SIZES
                or self.db_div not in VALID_DB_DIVS
                or self.floor not in VALID_FLOORS
                or self.nz not in VALID_NZ
                or type(self.channels) is not tuple or len(self.channels) != 4
                or any(type(v) is not bool for v in self.channels)
                or type(self.ch_live) is not tuple or len(self.ch_live) != 4
                or any(type(v) is not bool for v in self.ch_live)
                or type(self.ch_max_hold) is not tuple or len(self.ch_max_hold) != 4
                or any(type(v) is not bool for v in self.ch_max_hold)
                or type(self.ch_min_hold) is not tuple or len(self.ch_min_hold) != 4
                or any(type(v) is not bool for v in self.ch_min_hold)
                or type(self.ch_freeze) is not tuple or len(self.ch_freeze) != 4
                or any(type(v) is not bool for v in self.ch_freeze)
                or type(self.ch_avg_on) is not tuple or len(self.ch_avg_on) != 4
                or any(type(v) is not bool for v in self.ch_avg_on)
                or type(self.ch_gains) is not tuple or len(self.ch_gains) != 4
                or any(not _is_int(v) or v not in VALID_GAINS for v in self.ch_gains)
                or type(self.ch_offsets) is not tuple or len(self.ch_offsets) != 4
                or any(not _is_num(v) or not -4.0 <= v <= 4.0 for v in self.ch_offsets)
                or type(self.xy_pair) is not tuple or len(self.xy_pair) != 2
                or any(not _is_int(v) or v not in range(4) for v in self.xy_pair)
                or any(not _is_num(v) for v in (
                    self.left, self.right, self.level, self.h_pos, self.ref_db,
                    self.cx1, self.cx2, self.cy1, self.cy2))
                or not -1 < self.level < 1
                or not -0.45 <= self.h_pos <= 0.45
                or not 0 <= self.left < self.right <= 1
                or not -60.0 <= self.ref_db <= 20.0
                or any(not 0.0 <= v <= 1.0 for v in (self.cx1, self.cx2, self.cy1, self.cy2))
                or any(m is not None and (not _is_num(m) or m < 0)
                       for m in (self.marker_a, self.marker_b))):
            raise ValueError("invalid instrument settings")

    @property
    def spec_bottom_db(self):
        return self.ref_db - GRID_VDIVS * self.db_div


def channel_layer_badge(config, i):
    """Single-source summary badge for a channel's active Spectrum trace layers."""
    if not config.channels[i]:
        return "OFF"
    layers = []
    if config.ch_live[i]:
        layers.append("LIVE")
    if config.ch_max_hold[i]:
        layers.append("MAX")
    if config.ch_min_hold[i]:
        layers.append("MIN")
    if config.ch_freeze[i]:
        layers.append("HOLD")
    if config.ch_avg_on[i] and config.avg_count > 1:
        layers.append("AVG")
    if not layers:
        return "HIDDEN"
    if len(layers) == 1:
        return "LIVE" if layers[0] == "LIVE" else f"{layers[0]} ONLY"
    return "+".join(layers)


def merge_controls(current, changes):
    """Apply validated partial updates while keeping synced alias fields coherent."""
    if not isinstance(changes, dict):
        raise TypeError("expected settings mapping")
    upd = dict(changes)
    # Keep hold and run_mode synchronized.
    if "hold" in upd and "run_mode" not in upd:
        if type(upd["hold"]) is not bool:
            raise ValueError("hold must be boolean")
        upd["run_mode"] = "stop" if upd["hold"] else "run"
    elif "run_mode" in upd and "hold" not in upd:
        if upd["run_mode"] not in VALID_RUN_MODES:
            raise ValueError("invalid run_mode")
        upd["hold"] = upd["run_mode"] == "stop"
    # Keep active gain synced with per-channel ch_gains.
    active = upd.get("channel", current.channel)
    if "gain" in upd and "ch_gains" not in upd:
        if _is_int(active) and active in range(4) and _is_int(upd["gain"]):
            g = list(current.ch_gains)
            g[active] = upd["gain"]
            upd["ch_gains"] = tuple(g)
    elif "ch_gains" in upd and "gain" not in upd:
        cg = upd["ch_gains"]
        if isinstance(cg, (list, tuple)) and len(cg) == 4 and _is_int(active) and active in range(4):
            upd["gain"] = cg[active]
    elif "channel" in upd and "gain" not in upd and "ch_gains" not in upd:
        if _is_int(active) and active in range(4):
            upd["gain"] = current.ch_gains[active]
    # Keep active max_hold/min_hold aliases synced with per-channel ch_max_hold/ch_min_hold.
    for flag, vec in (("max_hold", "ch_max_hold"), ("min_hold", "ch_min_hold")):
        if flag in upd and vec not in upd:
            if type(upd[flag]) is not bool:
                raise ValueError(f"{flag} must be boolean")
            if _is_int(active) and active in range(4):
                arr = list(getattr(current, vec))
                arr[active] = upd[flag]
                upd[vec] = tuple(arr)
        elif vec in upd and flag not in upd:
            arr = upd[vec]
            if isinstance(arr, (list, tuple)) and len(arr) == 4 and _is_int(active) and active in range(4):
                upd[flag] = arr[active]
        elif "channel" in upd and flag not in upd and vec not in upd:
            if _is_int(active) and active in range(4):
                upd[flag] = getattr(current, vec)[active]
    # Keep per-channel average overlay synced with avg_count cleanly.
    if "ch_avg_on" in upd and "avg_count" not in upd:
        arr = upd["ch_avg_on"]
        if isinstance(arr, (list, tuple)) and len(arr) == 4 and any(arr) and current.avg_count <= 1:
            upd["avg_count"] = 8
    elif "avg_count" in upd and "ch_avg_on" not in upd:
        if _is_int(upd["avg_count"]) and _is_int(active) and active in range(4):
            arr = list(current.ch_avg_on)
            if upd["avg_count"] > 1:
                arr[active] = True
            else:
                arr = [False, False, False, False]
            upd["ch_avg_on"] = tuple(arr)
    # Keep legacy floor synced with ref_db / db_div when floor alone is changed.
    if "floor" in upd and "db_div" not in upd and "ref_db" not in upd:
        if upd["floor"] not in VALID_FLOORS:
            raise ValueError("invalid floor")
        upd["ref_db"] = 0.0
        upd["db_div"] = {-60: 10, -90: 10, -120: 15, -150: 20}[upd["floor"]]
    # Sync trig_src if only channel changed AND trig_src was previously tracking channel.
    if "channel" in upd and "trig_src" not in upd and current.trig_src == current.channel:
        upd["trig_src"] = upd["channel"]
    return replace(current, **upd)


def window(raw, settings, *, force=False):
    """Align a capture around a qualified trigger edge with holdoff and h_pos."""
    n = raw.shape[1]
    span = min(n, settings.span)
    trig_offset = int(round(span * (0.5 + settings.h_pos)))
    trig_offset = max(1, min(span - 1, trig_offset))
    center = n // 2
    status = "FREE"
    if settings.edge != "free" and not force:
        src = settings.trig_src if settings.trig_src is not None else settings.channel
        samples = raw[src]
        thresh = settings.level * 32768
        high = samples >= thresh
        rising = (~high[:-1]) & high[1:]
        falling = high[:-1] & (~high[1:])
        if settings.edge == "rising":
            mask = rising
        elif settings.edge == "falling":
            mask = falling
        else:
            mask = rising | falling
        crossings = np.flatnonzero(mask) + 1
        lo = max(trig_offset, settings.holdoff)
        hi = n - (span - trig_offset)
        edges = crossings[(crossings >= lo) & (crossings <= hi)]
        if edges.size:
            target = max(lo, min(hi, center))
            center = int(edges[np.argmin(np.abs(edges - target))])
            status = "TRIG"
        else:
            status = "WAIT" if settings.trig_mode in ("normal", "single") else "AUTO"
    elif force:
        status = "TRIG"
    start = max(0, min(n - span, center - trig_offset))
    return raw[:, start:start + span].astype(np.float32) / 32768, status, start


def db(value):
    return 20 * np.log10(np.maximum(value, 1e-10))


def clipped(raw):
    # The board sign extends 14-bit samples, then Capture left-aligns the values.
    return (raw.min(axis=1) <= -32768) | (raw.max(axis=1) >= 32764)


def _snap_int(value):
    nearest = round(value)
    return nearest if math.isclose(value, nearest, rel_tol=1e-12, abs_tol=0.0) else None


def nyquist_zone(fs, passband):
    """Return the 1-indexed Nyquist zone if passband stays within one zone."""
    half = fs / 2
    low, high = passband
    if not (0 <= low < high and math.isfinite(high)):
        raise ValueError("expected an ascending positive passband")
    low_z = low / half
    near = _snap_int(low_z)
    zone = near if near is not None else math.floor(low_z)
    bound = (zone + 1) * half
    if high > bound and not math.isclose(high, bound, rel_tol=1e-12, abs_tol=0.0):
        raise ValueError("passband crosses a Nyquist boundary")
    return zone + 1


def effective_band(fs, settings, passband=None):
    """Resolve the active RF frequency band [low, high] Hz from physical passband or nz."""
    if passband is not None:
        return tuple(passband), nyquist_zone(fs, passband), True
    half = fs / 2
    nz = settings.nz
    return ((nz - 1) * half, nz * half), nz, False


def frequency_axis(fs, n, settings, passband=None):
    """Return ascending frequencies and their original rFFT bins.

    A front-end passband is a physical assumption. Without one, frequencies
    are digital aliases in [0, fs/2] unless a Nyquist zone > 1 is explicitly selected.
    """
    if passband is not None:
        low, high = passband
        nyquist_zone(fs, (low, high))
    else:
        half = fs / 2
        low, high = (settings.nz - 1) * half, settings.nz * half
    start, stop = (low + (high - low) * u for u in (settings.left, settings.right))
    a, b = start * n / fs, stop * n / fs
    first = _snap_int(a) if _snap_int(a) is not None else math.ceil(a)
    last = _snap_int(b) if _snap_int(b) is not None else math.floor(b)
    if last - first < 1:
        raise ValueError("need two or more FFT bins inside the selected band")
    k = np.arange(first, last + 1)
    return k * (fs / n), np.abs((k + n // 2) % n - n // 2)


@lru_cache(maxsize=32)
def window_weights(kind, n):
    """Return periodic window weights and exact ENBW in bins (pure NumPy)."""
    if kind == "hann":
        w = np.hanning(n + 1)[:-1]
    elif kind == "blackman_harris":
        p = (2.0 * np.pi / n) * np.arange(n, dtype=np.float64)
        w = 0.35875 - 0.48829 * np.cos(p) + 0.14128 * np.cos(2 * p) - 0.01168 * np.cos(3 * p)
    elif kind == "flat_top":
        p = (2.0 * np.pi / n) * np.arange(n, dtype=np.float64)
        w = (0.21557895 - 0.41663158 * np.cos(p) + 0.277263158 * np.cos(2 * p)
             - 0.083578947 * np.cos(3 * p) + 0.006947368 * np.cos(4 * p))
    elif kind == "kaiser":
        w = np.kaiser(n + 1, 10.0)[:-1]
    elif kind == "rect":
        w = np.ones(n, dtype=np.float64)
    else:
        raise ValueError(f"unsupported window {kind!r}")
    w_sum = float(w.sum())
    enbw_bins = float(n * np.sum(w * w) / (w_sum * w_sum))
    return w, w_sum, enbw_bins


@lru_cache(maxsize=32)
def window_weights_f32(kind, n):
    """Cached float32 window weights derived from window_weights() for fast live DSP."""
    w, w_sum, enbw_bins = window_weights(kind, n)
    return np.ascontiguousarray(w, dtype=np.float32), np.float32(w_sum), enbw_bins


def spectrum(raw, fs, settings, passband=None, *, channels=None, fast=False):
    """Windowed amplitude spectrum in dBFS, including exact DC and Nyquist."""
    n = min(raw.shape[1], settings.fft_size)
    seg = raw[:, :n] if n == raw.shape[1] else raw[:, -n:]
    freq, bins = frequency_axis(fs, n, settings, passband)
    if fast:
        ch_list = tuple(channels) if channels is not None else (0, 1, 2, 3)
        win_f32, w_sum, _ = window_weights_f32(settings.window, n)
        sub = seg[list(ch_list)].astype(np.float32)
        sub *= win_f32
        peak = np.abs(np.fft.rfft(sub, axis=1)).astype(np.float32)
        peak *= np.float32(2.0 / (32768.0 * float(w_sum)))
        peak[:, (0, -1)] *= np.float32(0.5)
        out = np.full((raw.shape[0], bins.size), -150.0, dtype=np.float32)
        out[list(ch_list)] = (np.float32(20.0) * np.log10(np.maximum(peak[:, bins], np.float32(1e-10)))).astype(np.float32)
        return freq, out
    win, w_sum, _ = window_weights(settings.window, n)
    peak = np.abs(np.fft.rfft(seg * win, axis=1)) * (2 / (32768 * w_sum))
    peak[:, (0, -1)] *= 0.5
    return freq, db(peak[:, bins])


def auto_scale_spectrum(levels_db):
    """Choose clean (ref_db, db_div) framing signal peak and noise floor on the 8-div grid."""
    arr = np.asarray(levels_db, dtype=np.float32)
    if arr.size == 0:
        return 0.0, 15
    p_max = float(np.max(arr))
    p_med = float(np.median(arr))
    ref_db = float(max(-60.0, min(20.0, math.ceil((p_max + 5.0) / 5.0) * 5.0)))
    needed = max(20.0, ref_db - (p_med - 10.0))
    db_div = 20
    for cand in VALID_DB_DIVS:
        if GRID_VDIVS * cand >= needed:
            db_div = cand
            break
    return ref_db, db_div


def peak_bin(y):
    # A pure DC or Nyquist component ties its adjacent bin after the Hann
    # window and single-sided scaling. Choose the endpoint for this tie.
    k = int(y.argmax())
    return k + 1 if k == y.size - 2 and k > 0 and y[k] == y[-1] else k


def envelope(y, columns):
    """Keep the minimum and maximum in temporal order per column, including the tail."""
    if y.size <= 2 * columns:
        return np.arange(y.size), y
    # Equal-size blocks, then the remainder. Keep the actual positions for sharp pulses.
    width = math.ceil(y.size / columns)
    stop = y.size // width * width
    a = y[:stop].reshape(-1, width)
    idx = np.sort(np.stack([a.argmin(1), a.argmax(1)], axis=1), axis=1)
    idx = (idx + np.arange(0, stop, width)[:, None]).ravel()
    if stop < y.size:
        tail = y[stop:]
        idx = np.append(idx, stop + np.sort([tail.argmin(), tail.argmax()]))
    return idx, y[idx]


def compute_math(samples, mode):
    """Evaluate real-time scope math channel from aligned float32 samples."""
    if mode == "off":
        return None
    if mode == "ch1-ch2":
        return samples[0] - samples[1]
    if mode == "ch1+ch2":
        return samples[0] + samples[1]
    if mode == "ch1*ch2":
        return samples[0] * samples[1]
    raise ValueError(f"unsupported math mode {mode!r}")


def top_peaks(freq, levels_db, count=4, min_sep_bins=6):
    """Find top separated local peaks on a 1D spectrum array."""
    n = levels_db.size
    if n < 3:
        k = int(levels_db.argmax())
        return [{"freq_hz": float(freq[k]), "db": float(levels_db[k]), "bin": k}]
    local = np.zeros(n, dtype=bool)
    local[1:-1] = (levels_db[1:-1] >= levels_db[:-2]) & (levels_db[1:-1] >= levels_db[2:])
    local[0] = levels_db[0] >= levels_db[1]
    local[-1] = levels_db[-1] >= levels_db[-2]
    cand = np.flatnonzero(local)
    order = cand[np.argsort(levels_db[cand])[::-1]]
    peaks = []
    for k in order:
        k = int(k)
        if all(abs(k - p["bin"]) >= min_sep_bins for p in peaks):
            peaks.append({"freq_hz": float(freq[k]), "db": float(levels_db[k]), "bin": k})
            if len(peaks) >= count:
                break
    return peaks


def scope_measurements(y, fs, *, fast=False):
    """Automated time-domain measurements for one float32 trace in FS units."""
    yf = np.asarray(y, dtype=np.float32 if fast else np.float64)
    vmin = float(yf.min())
    vmax = float(yf.max())
    vpp = vmax - vmin
    vmean = float(yf.mean(dtype=np.float64))
    vrms = float(np.sqrt(np.mean(yf * yf, dtype=np.float64)))
    freq_hz = period_s = duty_pct = rise_s = None
    if vpp >= 1e-3 and yf.size >= 8:
        mid = 0.5 * (vmin + vmax)
        hyst = 0.05 * vpp
        # Hysteresis state machine via vectorized level crossings
        hi = yf >= (mid + hyst)
        lo = yf <= (mid - hyst)
        # Reconstruct clean binary state
        state = np.empty(yf.size, dtype=np.int8)
        cur = 1 if yf[0] >= mid else 0
        # Fast transition indices where hi or lo is asserted
        trans = np.flatnonzero(hi | lo)
        if trans.size:
            vals = hi[trans].astype(np.int8)
            state[:trans[0]] = cur
            if trans.size > 1:
                state[trans[0]:trans[-1]] = np.repeat(vals[:-1], np.diff(trans))
            state[trans[-1]:] = vals[-1]
            rises = np.flatnonzero((state[:-1] == 0) & (state[1:] == 1)) + 1
            falls = np.flatnonzero((state[:-1] == 1) & (state[1:] == 0)) + 1
            if rises.size >= 2:
                # Interpolate sub-sample crossings around mid
                def _interp(idx):
                    a = yf[idx - 1]
                    b = yf[idx]
                    d = b - a
                    frac = np.where(np.abs(d) > 1e-12, (mid - a) / np.where(np.abs(d) > 1e-12, d, 1.0), 0.0)
                    return (idx - 1) + np.clip(frac, 0.0, 1.0)
                r_pos = _interp(rises)
                periods = np.diff(r_pos)
                if periods.size and np.mean(periods) > 0:
                    period_s = float(np.mean(periods) / fs)
                    freq_hz = float(1.0 / period_s)
                    if falls.size:
                        f_pos = _interp(falls)
                        highs = []
                        for r0, r1 in zip(r_pos[:-1], r_pos[1:]):
                            f_between = f_pos[(f_pos > r0) & (f_pos < r1)]
                            if f_between.size:
                                highs.append((f_between[0] - r0) / (r1 - r0))
                        if highs:
                            duty_pct = float(100.0 * np.mean(highs))
            # 10% - 90% rise time near the middle rising edge
            if rises.size:
                v10 = vmin + 0.1 * vpp
                v90 = vmin + 0.9 * vpp
                r_mid = int(rises[len(rises) // 2])
                # Walk back to <= v10 and forward to >= v90 within a quarter period
                half_w = max(4, min(r_mid, yf.size - 1 - r_mid,
                                    int(round(period_s * fs * 0.4)) if period_s else 128))
                seg_lo = yf[r_mid - half_w:r_mid + 1]
                seg_hi = yf[r_mid:r_mid + half_w + 1]
                i10 = np.flatnonzero(seg_lo <= v10)
                i90 = np.flatnonzero(seg_hi >= v90)
                if i10.size and i90.size:
                    t10 = (r_mid - half_w) + int(i10[-1])
                    t90 = r_mid + int(i90[0])
                    if t90 > t10:
                        # Linear interpolate endpoints
                        if t10 + 1 < yf.size and yf[t10 + 1] != yf[t10]:
                            t10 = t10 + (v10 - yf[t10]) / (yf[t10 + 1] - yf[t10])
                        if t90 > 0 and yf[t90] != yf[t90 - 1]:
                            t90 = (t90 - 1) + (v90 - yf[t90 - 1]) / (yf[t90] - yf[t90 - 1])
                        if t90 > t10:
                            rise_s = float((t90 - t10) / fs)

    # Dynamic range / SINAD / ENOB estimate from Hann FFT of AC component
    # In fast live Scope mode, cap FFT window to 2048 pts so large spans stay snappy.
    snr_db = enob = None
    n = yf.size
    if n >= 64:
        fft_n = min(n, 2048) if fast else n
        if fft_n < n:
            off = (n - fft_n) // 2
            seg_y = yf[off:off + fft_n]
            ac = seg_y - float(seg_y.mean(dtype=np.float64))
        else:
            ac = yf - vmean
        if fast:
            win, w_sum, _ = window_weights_f32("hann", fft_n)
            mag = np.abs(np.fft.rfft(ac.astype(np.float32) * win)).astype(np.float32) * np.float32(2.0 / float(w_sum))
            mag2 = mag * mag
        else:
            win, w_sum, _ = window_weights("hann", fft_n)
            mag2 = (np.abs(np.fft.rfft(ac * win)) * (2.0 / w_sum)) ** 2
        mag2[0] = 0.0
        mag2[-1] *= 0.25
        if mag2.size > 8:
            k_sig = int(np.argmax(mag2[2:])) + 2
            sig_mask = np.zeros_like(mag2, dtype=bool)
            sig_mask[max(1, k_sig - 3):min(mag2.size, k_sig + 4)] = True
            sig_p = float(np.sum(mag2[sig_mask]))
            noise_p = float(np.sum(mag2[~sig_mask]))
            if sig_p > 1e-12 and noise_p > 1e-20 and sig_p > 10.0 * noise_p / max(1, mag2.size):
                snr_db = float(10.0 * math.log10(sig_p / noise_p))
            else:
                # Quiet/noise-dominated input: full-scale-referred idle dynamic range
                ac_pwr = float(2.0 * np.mean(ac * ac))
                snr_db = float(-10.0 * math.log10(max(ac_pwr, 1e-20)))
            enob = float((snr_db - 1.7609) / 6.0206)

    return {
        "vpp": round(vpp, 5),
        "vrms": round(vrms, 5),
        "vmin": round(vmin, 5),
        "vmax": round(vmax, 5),
        "vmean": round(vmean, 5),
        "freq_hz": freq_hz,
        "period_s": period_s,
        "duty_pct": round(duty_pct, 2) if duty_pct is not None else None,
        "rise_s": rise_s,
        "snr_db": round(snr_db, 2) if snr_db is not None else None,
        "enob": round(enob, 2) if enob is not None else None,
    }


def spectrum_measurements(freq, levels_db, fs, fft_size, window_kind, marker_a=None, marker_b=None):
    """Automated frequency-domain measurements: peaks, SFDR, NSD, OBW 99%, channel power."""
    _, _, enbw_bins = window_weights(window_kind, fft_size)
    df_hz = fs / fft_size
    rbw_hz = enbw_bins * df_hz
    sep = max(6, int(round(enbw_bins * 3)), levels_db.size // 40)
    peaks = top_peaks(freq, levels_db, count=4, min_sep_bins=sep)
    peak_f = peaks[0]["freq_hz"] if peaks else float(freq[0])
    peak_db = peaks[0]["db"] if peaks else float(levels_db[0])
    peak_k = peaks[0]["bin"] if peaks else 0

    # SFDR (dBc): strongest spur outside the main peak lobe (+/- 4 bins) and DC (if peak != DC)
    guard = max(4, int(round(enbw_bins * 3)))
    spur_mask = np.ones(levels_db.size, dtype=bool)
    spur_mask[max(0, peak_k - guard):min(levels_db.size, peak_k + guard + 1)] = False
    if freq[0] == 0.0 and peak_k > guard:
        spur_mask[:min(3, levels_db.size)] = False
    sfdr_dbc = float(peak_db - float(levels_db[spur_mask].max())) if np.any(spur_mask) else 0.0

    # Median noise spectral density (dBFS/Hz)
    med_db = float(np.median(levels_db))
    noise_floor_dbfs_hz = med_db - 10.0 * math.log10(max(rbw_hz, 1.0))

    # Channel power & 99% OBW across visible frequency band
    lin_p = 10.0 ** (np.asarray(levels_db, dtype=np.float64) / 10.0)
    tot_p = float(np.sum(lin_p))
    ch_power_dbfs = 10.0 * math.log10(max(tot_p / enbw_bins, 1e-20))
    obw_99_hz = 0.0
    if tot_p > 0.0 and freq.size >= 2:
        cum = np.cumsum(lin_p) / tot_p
        i_lo = int(np.searchsorted(cum, 0.005))
        i_hi = min(freq.size - 1, int(np.searchsorted(cum, 0.995)))
        obw_99_hz = float(max(0.0, freq[i_hi] - freq[i_lo]))

    def _sample_marker(f_hz):
        if f_hz is None or freq.size == 0:
            return None
        if f_hz < freq[0] or f_hz > freq[-1]:
            return None
        k = int(np.argmin(np.abs(freq - f_hz)))
        return {"freq_hz": float(freq[k]), "db": float(levels_db[k]), "bin": k}

    ma = _sample_marker(marker_a)
    mb = _sample_marker(marker_b)
    delta = None
    if ma and mb:
        delta = {"df_hz": mb["freq_hz"] - ma["freq_hz"], "ddb": mb["db"] - ma["db"]}

    return {
        "rbw_hz": round(rbw_hz, 1),
        "df_hz": round(df_hz, 1),
        "window": window_kind,
        "fft_size": fft_size,
        "peaks": peaks,
        "peak_freq_hz": peak_f,
        "peak_db": round(peak_db, 2),
        "sfdr_dbc": round(sfdr_dbc, 2),
        "noise_floor_dbfs_hz": round(noise_floor_dbfs_hz, 2),
        "channel_power_dbfs": round(ch_power_dbfs, 2),
        "obw_99_hz": obw_99_hz,
        "marker_a": ma,
        "marker_b": mb,
        "marker_delta": delta,
    }


def cursor_readout(settings, fs, freq=None):
    """Compute exact physical cursor deltas for active view."""
    if not settings.cursors:
        return None
    if settings.view == "spectrum" and freq is not None and freq.size >= 2:
        f0, f1 = float(freq[0]), float(freq[-1])
        fa = f0 + (f1 - f0) * settings.cx1
        fb = f0 + (f1 - f0) * settings.cx2
        top = settings.ref_db
        bot = settings.spec_bottom_db
        ya = top - (top - bot) * settings.cy1
        yb = top - (top - bot) * settings.cy2
        return {"kind": "spectrum", "x1": fa, "x2": fb, "dx": fb - fa,
                "y1": ya, "y2": yb, "dy": yb - ya}
    if settings.view == "scope":
        span = settings.span
        trig_offset = int(round(span * (0.5 + settings.h_pos)))
        t0 = -trig_offset / fs
        t1 = (span - 1 - trig_offset) / fs
        ta = t0 + (t1 - t0) * settings.cx1
        tb = t0 + (t1 - t0) * settings.cx2
        dt = tb - ta
        g = settings.ch_gains[settings.channel]
        off = settings.ch_offsets[settings.channel]
        # Full vertical scale is +/- (1 / g) shifted by offset_div (8 vertical divs -> 0.25/g per div)
        vdiv = 0.25 / g
        top = (GRID_VDIVS / 2 - off) * vdiv
        bot = (-GRID_VDIVS / 2 - off) * vdiv
        ya = top - (top - bot) * settings.cy1
        yb = top - (top - bot) * settings.cy2
        return {"kind": "scope", "x1": ta, "x2": tb, "dx": dt,
                "inv_dx": (1.0 / abs(dt)) if abs(dt) > 1e-15 else None,
                "y1": ya, "y2": yb, "dy": yb - ya}
    return None


class TraceHistory:
    """Single-source persistence buffers for Scope & Spectrum traces and Waterfall."""

    WATERFALL_ROWS = 96
    WATERFALL_COLS = 512

    def __init__(self):
        self.reset()

    def reset(self):
        self._spec_key = None
        self._scope_key = None
        self.spec_n = 0
        self._spec_ch_n = [0, 0, 0, 0]
        self._spec_avg_n = [0, 0, 0, 0]
        self._spec_hold_set = [False, False, False, False]
        self.spec_max = None
        self.spec_min = None
        self.spec_hold = None
        self.spec_avg_lin = None
        self.wf_buf = None
        self.wf_rows = 0
        self.scope_n = 0
        self.scope_avg = None
        self.scope_min = None
        self.scope_max = None
        self.last_scope = None

    def reset_channel(self, ch):
        """Clear hold/average/reference history for a single channel (and waterfall if cleared)."""
        if ch in range(4):
            self._spec_ch_n[ch] = 0
            self._spec_avg_n[ch] = 0
            self._spec_hold_set[ch] = False
            if self.spec_max is not None:
                self.spec_max[ch] = -150.0
            if self.spec_min is not None:
                self.spec_min[ch] = 0.0
            if self.spec_hold is not None:
                self.spec_hold[ch] = -150.0
            if self.spec_avg_lin is not None:
                self.spec_avg_lin[ch] = 1e-15
            if self.wf_buf is not None:
                self.wf_buf.fill(-150.0)
                self.wf_rows = 0
            if self.scope_min is not None and self.last_scope is not None:
                self.scope_min[ch] = self.last_scope[ch]
                self.scope_max[ch] = self.last_scope[ch]
                self.scope_avg[ch] = self.last_scope[ch]

    def sync_freeze(self, freeze_flags, levels_db, enabled=(0, 1, 2, 3)):
        """Latch frozen Hold/Reference snapshot on rising edge of ch_freeze[i], clear on falling edge."""
        if levels_db is None:
            return
        lv = np.asarray(levels_db, dtype=np.float32)
        if self.spec_hold is None or self.spec_hold.shape != lv.shape:
            self.spec_hold = np.full(lv.shape, -150.0, dtype=np.float32)
            self._spec_hold_set = [False, False, False, False]
        for i in range(4):
            if not freeze_flags[i]:
                self._spec_hold_set[i] = False
            elif i in enabled and not self._spec_hold_set[i]:
                self.spec_hold[i] = lv[i]
                self._spec_hold_set[i] = True

    def update_spectrum(self, key, levels_db, avg_count, active_ch, enabled=(0, 1, 2, 3), freeze=(False, False, False, False)):
        lv = np.asarray(levels_db, dtype=np.float32)
        ch_list = tuple(enabled) if enabled is not None else (0, 1, 2, 3)
        if self._spec_key != key:
            self._spec_key = key
            self.spec_n = 0
            self._spec_ch_n = [0, 0, 0, 0]
            self._spec_avg_n = [0, 0, 0, 0]
            self._spec_hold_set = [False, False, False, False]
            self.spec_max = np.full(lv.shape, -150.0, dtype=np.float32)
            self.spec_min = np.full(lv.shape, 0.0, dtype=np.float32)
            self.spec_hold = np.full(lv.shape, -150.0, dtype=np.float32)
            self.spec_avg_lin = np.full(lv.shape, 1e-15, dtype=np.float32)
            for i in ch_list:
                self.spec_max[i] = lv[i]
                self.spec_min[i] = lv[i]
                self._spec_ch_n[i] = 1
                if avg_count > 1:
                    self.spec_avg_lin[i] = np.power(np.float32(10.0), lv[i] * np.float32(0.1))
                    self._spec_avg_n[i] = 1
            self.wf_buf = np.full((self.WATERFALL_ROWS, self.WATERFALL_COLS), -150.0, dtype=np.float32)
            self.wf_rows = 0
        else:
            for i in ch_list:
                if self._spec_ch_n[i] == 0:
                    self.spec_max[i] = lv[i]
                    self.spec_min[i] = lv[i]
                    self._spec_ch_n[i] = 1
                else:
                    np.maximum(self.spec_max[i], lv[i], out=self.spec_max[i])
                    np.minimum(self.spec_min[i], lv[i], out=self.spec_min[i])
                    self._spec_ch_n[i] += 1
                if avg_count > 1:
                    lin = np.power(np.float32(10.0), lv[i] * np.float32(0.1))
                    if self._spec_avg_n[i] == 0:
                        self.spec_avg_lin[i] = lin
                        self._spec_avg_n[i] = 1
                    else:
                        alpha = np.float32(1.0 / min(self._spec_avg_n[i] + 1, avg_count))
                        self.spec_avg_lin[i] = (np.float32(1.0) - alpha) * self.spec_avg_lin[i] + alpha * lin
                        self._spec_avg_n[i] += 1
                else:
                    self._spec_avg_n[i] = 0
        self.sync_freeze(freeze, lv, ch_list)
        self.spec_n += 1
        if avg_count > 1:
            avg_db = np.full(lv.shape, -150.0, dtype=np.float32)
            for i in ch_list:
                avg_db[i] = np.float32(10.0) * np.log10(np.maximum(self.spec_avg_lin[i], np.float32(1e-20)))
        else:
            avg_db = lv
        # Downsample active channel to fixed-width waterfall row using max-pooling so spurs stay visible
        row = self._pool_max(avg_db[active_ch] if avg_count > 1 else lv[active_ch],
                             self.WATERFALL_COLS)
        self.wf_buf[1:] = self.wf_buf[:-1]
        self.wf_buf[0] = row
        self.wf_rows = min(self.WATERFALL_ROWS, self.wf_rows + 1)
        return avg_db, self.spec_max, self.spec_min, row

    def update_scope(self, key, samples, avg_count):
        sf = np.asarray(samples, dtype=np.float32)
        if self._scope_key != key:
            self._scope_key = key
            self.scope_n = 0
            self.scope_avg = sf.copy()
            self.scope_min = sf.copy()
            self.scope_max = sf.copy()
        else:
            if avg_count > 1:
                alpha = np.float32(1.0 / min(self.scope_n + 1, avg_count))
                self.scope_avg = (np.float32(1.0) - alpha) * self.scope_avg + alpha * sf
            else:
                self.scope_avg = sf.copy()
            np.minimum(self.scope_min, sf, out=self.scope_min)
            np.maximum(self.scope_max, sf, out=self.scope_max)
        self.scope_n += 1
        self.last_scope = self.scope_avg if avg_count > 1 else sf
        return self.last_scope, self.scope_min, self.scope_max

    @staticmethod
    def _pool_max(y, cols):
        n = y.size
        if n <= cols:
            x_old = np.linspace(0.0, 1.0, n)
            x_new = np.linspace(0.0, 1.0, cols)
            return np.interp(x_new, x_old, y).astype(np.float32)
        edges = np.linspace(0, n, cols + 1, dtype=int)
        return np.maximum.reduceat(y, edges[:-1]).astype(np.float32)


class Demo:
    """Explicit synthetic source with one stable tone and one moving interferer per input."""
    from rfsoc import Capture
    fs = Capture.fs
    size = 65536

    def __init__(self):
        self.phase = 0
        self.rng = np.random.default_rng(76)
        self.t = np.arange(self.size) * (2 * np.pi / self.size)

    def read(self):
        self.phase += 0.14
        output = self.rng.normal(0, 0.00038, (4, self.size))
        for i, k in enumerate((512, 1104, 1792, 2696)):
            output[i] += 0.65 * np.sin(self.t * k + self.phase * (i + 1))
            output[i] += 0.056 * np.cos(self.t * (2 * k) + 1.4 * i)
            output[i] += 0.013 * np.sin(self.t * (8500 + i * 6100 + 730 * np.cos(self.phase + i)))
        return np.rint(output * 32768).astype(np.int16)
