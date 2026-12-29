# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
"""Survey a saved .npy of simultaneous signed ADC records. No hardware access."""

import argparse
import csv
from pathlib import Path

import numpy as np

from measure import Controls, clipped, spectrum
from rfsoc import Capture


# !HEURISTIC!: A local maximum within two bins must rise above the
# surrounding median by 10 dB in half the records, or 18 dB in one.
STEADY_DB, BURST_DB = 10, 18
GROUPS = ("A+B", "A only", "B only", "C/D only")
FIELDS = ("group", "duration", "hits", "records", "folded_MHz", "bin_kHz", "half_bin_kHz",
          "Fs_minus_f_MHz", "Fs_plus_f_MHz", "rank_dBFS",
          *(f"{ch}_{stat}_dBFS" for stat in ("mean", "max") for ch in "ABCD"),
          "A_minus_B_dB", "A_minus_maxCD_dB", "B_minus_maxCD_dB")


def _excess(power):
    # !HEURISTIC!: 16 reference bins per side, excluding the Hann main lobe.
    windows = np.lib.stride_tricks.sliding_window_view(
        np.pad(power, ((0, 0), (18, 18)), mode="reflect"), 37, axis=1)
    # !HEURISTIC!: Half-bin tones and Hann-windowed DC/Nyquist can tie.
    # Resolve neighboring maxima within 0.5 dB consistently across inputs.
    pick = power * 10**0.05 >= windows[:, :, 16:21].max(axis=2)
    pick[:, -2] &= ~pick[:, -1]
    pick[:, 1:] &= ~pick[:, :-1]
    neighbors = windows[pick]
    floor = np.median(np.hstack((neighbors[:, :16], neighbors[:, -16:])), axis=1)
    excess = np.zeros_like(power)
    excess[pick] = 10 * np.log10(power[pick] / floor)
    return excess


def analyze(records):
    """Return ranked narrow peaks and each input's median mean-power bin in dBFS."""
    if (records.dtype != np.int16 or records.ndim != 3 or records.shape[1] != 4
            or len(records) < 2 or records.shape[2] < 64 or records.shape[2] % 2):
        raise ValueError("expected int16 (records, 4, samples), two or more records of even length >= 64")
    n, _, size = records.shape
    total = np.zeros((4, size // 2 + 1))
    peak = np.zeros_like(total)
    sums = np.zeros((len(GROUPS), total.shape[1]))
    bursts = np.zeros_like(sums)
    counts = np.zeros_like(sums, dtype=int)
    settings = Controls(fft_size=65536)
    for raw in records:
        freq, levels = spectrum(raw, Capture.fs, settings)
        power = 10 ** (levels / 10)
        total += power
        np.maximum(peak, power, out=peak)
        a, b, c, d = _excess(power)
        # Compare simultaneous records before accumulating. Rank joint peaks
        # by the weaker input, independent peaks by their own hit records.
        for g, (rise, level) in enumerate((
            (np.minimum(a, b), np.minimum(power[0], power[1])),
            (np.where(b < STEADY_DB, a, 0), power[0]),
            (np.where(a < STEADY_DB, b, 0), power[1]),
            (np.where(np.maximum(a, b) < STEADY_DB, np.maximum(c, d), 0),
             np.where(c >= d, power[2], power[3])),
        )):
            hits = rise >= STEADY_DB
            counts[g] += hits
            sums[g] += level * hits
            np.maximum(bursts[g], level, where=rise >= BURST_DB, out=bursts[g])

    means = 10 * np.log10(total / n)
    maxima = 10 * np.log10(peak)
    step = freq[1] / 1e3
    fs = Capture.fs / 1e6
    rows = []
    for g, k in zip(*np.nonzero((2 * counts >= n) | (bursts > 0))):
        f = freq[k] / 1e6
        mean = means[:, k]
        cd = max(mean[2:])
        hits = counts[g, k]
        steady = 2 * hits >= n
        rank = sums[g, k] / hits if steady else bursts[g, k]
        rows.append(dict(zip(FIELDS, (
            GROUPS[g], "persistent" if steady else "transient", hits, n, f,
            step, step / 2, fs - f, fs + f, 10 * np.log10(rank),
            *mean, *maxima[:, k], mean[0] - mean[1], mean[0] - cd, mean[1] - cd))))
    return sorted(rows, key=lambda row: -row["rank_dBFS"]), np.median(means, axis=1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--output", type=Path, help="CSV of all qualifying peaks")
    parser.add_argument("--top", type=int, default=5, help="printed peaks per group and duration")
    args = parser.parse_args()
    if args.top < 1 or (args.output and args.capture.resolve() == args.output.resolve()):
        parser.error("use a positive --top and a separate output file")
    records = np.load(args.capture, mmap_mode="r", allow_pickle=False)
    rows, median = analyze(records)
    count, _, size = records.shape
    step = Capture.fs / size / 1e3
    print(f"{count} simultaneous records, Hann, {step:g} kHz bins, nominal rounding +/-{step / 2:g} kHz")
    print(f"Records at ADC rails A B C D {np.sum([clipped(x) for x in records], axis=0)}")
    print(f"Median bin levels in dBFS A B C D {median.round(1)}")
    print(f"Heuristic peaks within +/-2 bins, {STEADY_DB} dB over local median in half the records"
          f" or {BURST_DB} dB once. 0.5 dB ties. DC and harmonics included.")
    print("A/B groups compare simultaneous hits. C/D only requires neither A nor B.")
    print("Channels show mean power in dBFS. Rank uses hit mean or transient peak, weaker for A+B.")
    print(f"Possible images k*Fs +/- f are indistinguishable. MHz with Fs = {Capture.fs / 1e6:g}.")
    print("Differences use dB. Ref is the higher of the C and D mean powers.")
    print("Group    Duration    Hits     Folded       Fs-f       Fs+f    Rank"
          "       A       B       C       D     A-B   A-Ref   B-Ref")
    if not rows:
        print("No qualifying narrow peaks.")
    shown = {}
    for row in rows:
        key = row["group"], row["duration"]
        shown[key] = shown.get(key, 0) + 1
        if shown[key] <= args.top:
            print("{group:8} {duration:10} {hits:5d} {folded_MHz:10.4f} {Fs_minus_f_MHz:10.4f}"
                  " {Fs_plus_f_MHz:10.4f} {rank_dBFS:7.1f} {A_mean_dBFS:7.1f} {B_mean_dBFS:7.1f}"
                  " {C_mean_dBFS:7.1f} {D_mean_dBFS:7.1f} {A_minus_B_dB:7.1f}"
                  " {A_minus_maxCD_dB:7.1f} {B_minus_maxCD_dB:7.1f}".format(**row))
    if args.output:
        with args.output.open("w", newline="") as file:
            writer = csv.DictWriter(file, FIELDS)
            writer.writeheader()
            writer.writerows(rows)


if __name__ == "__main__":
    main()
