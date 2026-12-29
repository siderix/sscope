# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
"""Two-port VNA. Frequencies are Hz, S is indexed [point, output, source].

Two external directional couplers feed ADCs A,B,C,D with a1,b1,a2,b2.
Sweep results are uncorrected receiver ratios until a SOLT kit is applied.
"""

from itertools import combinations
from pathlib import Path

import numpy as np

from measure import clipped
from rfsoc import Capture


def _grid(capture, start_hz, stop_hz, points):
    step = capture.fs / capture.period
    last = capture.period // 2 - 1
    if not step <= start_hz < stop_hz <= last * step:
        raise ValueError(f"sweep must increase within {step:g}..{last * step:g} Hz")
    if isinstance(points, bool) or not isinstance(points, (int, np.integer)) or not 2 <= points <= last:
        raise ValueError(f"expected 2..{last} sweep points")
    bins = np.rint(np.linspace(start_hz, stop_hz, points) / step).astype(int)
    if np.any(np.diff(bins) <= 0):
        raise ValueError("duplicate tone bins, widen span or reduce points")
    return bins, bins * step


def sweep(capture, start_hz, stop_hz, points, amplitude, *, averages=1):
    """Drive DAC A then B via an explicitly transmit-enabled Capture."""
    bins, f = _grid(capture, start_hz, stop_hz, points)
    if isinstance(averages, bool) or not isinstance(averages, (int, np.integer)) or averages < 1:
        raise ValueError("averages must be a positive integer")
    s = np.zeros((len(f), 2, 2), complex)
    period = capture.period
    phase = (-2j * np.pi / period) * np.arange(period)
    for source in (0, 1):
        for i, k in enumerate(bins):
            # Single coherent DFT bin in peak full-scale units. Each record
            # spans whole periods, so fold before projecting onto the tone.
            kernel = np.exp(phase * k) * (2 / (32768 * period))
            for _ in range(averages):
                adc = capture.tone(source, int(k), amplitude)
                if clipped(adc).any():
                    raise ValueError(f"ADC clipping at {f[i]} Hz driving port {source + 1}")
                waves = adc.reshape(4, -1, period).mean(axis=1) @ kernel
                ref = waves[2 * source]
                # !HEURISTIC!: Reject incident tones below -60 dBFS peak.
                if abs(ref) < 1e-3:
                    raise ValueError(f"weak reference a{source + 1} at {f[i]} Hz")
                # Each capture can start at a different common phase.
                s[i, :, source] += waves[1::2] / ref
    return f, s / averages


def demo(start_hz=300e6, stop_hz=2.1e9, points=301):
    """Synthetic 50-ohm series RLC followed by a matched isolator and delay."""
    _, f = _grid(Capture, start_hz, stop_hz, points)
    # Series R = 10 ohms, L = 100 nH, C chosen for resonance at 1.2 GHz.
    z = 10 + 2j * np.pi * 100e-9 * (f - (1.2e9)**2 / f)
    reflection = z / (100 + z)
    transmission = 100 / (100 + z)
    delay = np.exp(-2j * np.pi * f * 0.7e-9)
    forward, reverse = 0.9 * delay, 0.1 * delay
    s = np.empty((len(f), 2, 2), complex)
    s[:, 0, 0] = reflection
    s[:, 1, 0] = transmission * forward
    s[:, 0, 1] = transmission * reverse
    s[:, 1, 1] = reflection * forward * reverse
    return f, s


_SOURCES = {
    "raw": "sScope raw uncalibrated receiver ratios",
    "demo": "sScope synthetic demo",
    "solt": "sScope SOLT corrected",
}


def _check(f, s):
    if (f.ndim != 1 or not f.size or not np.isfinite(f).all()
            or f[0] <= 0 or np.any(np.diff(f) <= 0)):
        raise ValueError("expected finite, increasing positive frequencies")
    if s.shape != (f.size, 2, 2) or not np.isfinite(s).all():
        raise ValueError("expected one finite complex two-port matrix per frequency")


def touchstone(f, s, *, source):
    """Write Touchstone 1.0 in S11, S21, S12, S22 order."""
    _check(f, s)
    lines = ["! " + _SOURCES[source], "# Hz S RI R 50"]
    for hz, matrix in zip(f, s):
        row = [hz]
        for z in matrix.T.flat:
            row.extend((z.real, z.imag))
        lines.append(" ".join(f"{v:.17g}" for v in row))
    return "\n".join(lines) + "\n"


def _read(path, *, raw):
    import skrf as rf

    network = rf.Network()
    network.read_touchstone(str(path))
    _check(network.f, network.s)
    if np.any(network.z0 != 50) or np.any(network.port_modes != "S"):
        raise ValueError(f"expected single-ended 50-ohm ports in {path}")
    label = network.comments.strip()
    if raw and (label != _SOURCES["raw"] or network.noisy or len(network.f) < 2):
        raise ValueError(f"expected raw sScope sweep in {path}")
    if not raw and label in _SOURCES.values():
        raise ValueError(f"expected a calibration standard model in {path}")
    return network


def load_raw(path):
    """Read an uncalibrated sScope .s2p for offline processing."""
    network = _read(path, raw=True)
    return network.f, network.s


def calibrate(f, s, directory):
    """Apply scikit-rf's 12-term SOLT on the original frequency grid.

    Both measured/ and ideal/ hold short, open, load and thru .s2p files.
    The three reflect standards terminate both ports independently. Isolation
    is assumed zero unless measured/isolation.s2p supplies a loaded sweep.
    """
    import skrf as rf
    from skrf.calibration import SOLT

    _check(f, s)
    directory = Path(directory)
    dut = rf.Network(f=f, f_unit="hz", s=s, z0=50)

    def read(path, raw=True):
        network = _read(directory / path, raw=raw)
        # Allow only roundoff from Touchstone unit conversion (e.g. GHz).
        if (network.f.shape != f.shape
                or not np.allclose(network.f, f, rtol=np.finfo(float).eps, atol=0)):
            raise ValueError(f"SOLT frequency grid mismatch in {path}")
        network.frequency = dut.frequency
        return network

    names = ("short.s2p", "open.s2p", "load.s2p", "thru.s2p")
    measured = [read("measured/" + name) for name in names]
    ideal = [read("ideal/" + name, raw=False) for name in names]
    path = "measured/isolation.s2p"
    isolation = read(path) if (directory / path).exists() else None

    # SOLT uses only S11 and S22 of the reflect standards. A least-squares
    # solver can silently return finite numbers for singular inputs.
    for standards in (measured, ideal):
        reflections = [x.s.diagonal(axis1=1, axis2=2) for x in standards[:3]]
        if any(np.any(a == b) for a, b in combinations(reflections, 2)):
            raise ValueError("short, open and load must be distinct on both ports")
        if np.any(standards[-1].s[:, (1, 0), (0, 1)] == 0):
            raise ValueError("thru must transmit in both directions")
    if isolation is not None and np.any((measured[-1].s - isolation.s)[:, (1, 0), (0, 1)] == 0):
        raise ValueError("thru must differ from isolation in both directions")
    if any(np.any(x.s[:, (1, 0), (0, 1)] != 0) for x in ideal[:3]):
        raise ValueError("SOL models must terminate the two ports independently")

    with np.errstate(divide="raise", invalid="raise", over="raise"):
        corrected = SOLT(measured=measured, ideals=ideal, isolation=isolation).apply_cal(dut)
    _check(f, corrected.s)
    return corrected.s
