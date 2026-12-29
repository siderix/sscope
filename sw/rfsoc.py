# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
"""Direct RFSoC 4x2 ports on RayNet's network_analyzer_2t2r overlay.

Use one exclusive context per board. Entering programs the FPGA and on-board
clocks and runs RFDC converter calibration and tile synchronization. No
external LO, up/downconverter or antenna module is configured. Digital zero
does not imply analog isolation. A control failure can prevent cleanup.
"""

from contextlib import closing
from importlib import import_module
from numbers import Integral, Real
import os
from pathlib import Path
import sys
import time

import numpy as np


def require_sync(binding_dir=None):
    """Check AMD multi-tile synchronization before reprogramming the fabric."""
    from rfdc_binding import ensure_mts, require_mts
    if binding_dir is not None and not (
        os.environ.get("SSCOPE_RFDC_BINDING") or os.environ.get("ORU_RFDC_BINDING") or ""
    ).strip():
        return ensure_mts(binding_dir)["capability"]
    return require_mts()


def _runtime(package, runtime):
    """Resolve the generated application against one explicit RayNet tree."""
    host = runtime / "crates/raynetc/templates/host"
    drivers = runtime / "crates/raynetc-drivers/templates/host"
    roots = {
        host: ("raynet_config", "raynet_packet", "raynet_host"),
        drivers / "rfdc": ("rfdc_control", "rfdc_waveform"),
        drivers / "packet_transport": ("packet_control",),
        drivers / "data_transport": ("data_dma", "capture_offload"),
        package / "applications/network_analyzer/host": ("raynet_network_analyzer",),
    }
    # These host modules use absolute sibling imports, some deferred until DMA.
    previous = sys.path[:]
    try:
        sys.path[:0] = map(str, roots)
        for directory, names in roots.items():
            for name in names:
                path = (directory / (name + ".py")).resolve(strict=True)
                if Path(import_module(name).__file__).resolve() != path:
                    raise ImportError(f"conflicting RayNet module, expected {path}")
        return sys.modules["raynet_network_analyzer"]
    finally:
        sys.path[:] = previous


def _host(driver, package):
    stem = package / "artifacts/network_analyzer_2t2r"
    host = driver.load(package / "raynet.host.json",
                       overlay=stem.with_suffix(".bit").resolve(strict=True),
                       hwh=stem.with_suffix(".hwh").resolve(strict=True))
    rfdc = host.config["rfdc"]
    if (rfdc["driver"] != "rfdc_rfsoc4x2" or rfdc["adc_sample_bits"] != 14
            or host.sample_rate_hz != Capture.fs or host.samples_per_beat != 16
            or host.max_probe_samples != Capture.period
            or host.max_capture_samples != Capture.capacity):
        raise ValueError("unexpected RFSoC 4x2 capture geometry")
    for kind, lanes in (("ADC", ("rx1_q", "rx1_i", "rx0_q", "rx0_i")),
                        ("DAC", ("tx_q", "tx_i"))):
        for letter, lane in zip("ABCD", lanes):
            port = rfdc[kind.lower() + "_ports"][kind + "_" + letter]
            if (port["stream"] != host.app_id + "." + lane or port["mode"] != "real"
                    or port["mixer"] != "bypass"
                    or port["interface"]["sampling_rate_mhz"] * 1e6 != Capture.fs):
                raise ValueError(f"unexpected {kind}_{letter} routing")
    # open_overlay uses this application's policy for peripheral bring-up.
    host.app["config"].update(program_lo_on_setup=False, program_duc_on_setup=False)
    return host


class Capture:
    """Read coherent real ADC records in connector order A, B, C, D."""

    fs = 4_915_200_000
    period = 8192
    capacity = 65536

    def __init__(self, package, runtime, *, size=capacity, allow_tx=False):
        if (not isinstance(size, Integral) or not 0 < size <= self.capacity
                or size % self.period):
            raise ValueError("size must be 1 to 8 whole periods of 8192 samples")
        if type(allow_tx) is not bool:
            raise TypeError("allow_tx must be a boolean")
        self.size = int(size)
        self._package = Path(package).resolve()
        self._runtime = Path(runtime).resolve()
        self._allow_tx = allow_tx
        self._hw = None

    def __enter__(self):
        if self._hw is not None:
            raise RuntimeError("capture is already open")
        self._driver = _runtime(self._package, self._runtime)
        self._hw = _host(self._driver, self._package).open_overlay()
        try:
            self._stop()
            # Even capture_arm primes replay RAM word zero. Initialize it
            # without ever enabling a source in a receive-only session.
            self._load(np.zeros(self._hw.host.samples_per_beat))
        except BaseException:
            self._close()
            raise
        return self

    def _close(self):
        if self._hw is not None:
            try:
                self._stop()
            finally:
                self._hw = None
                self._driver.capture_offload.REGISTRY.discard_all()

    def __exit__(self, *exc):
        self._close()

    def _stop(self):
        error = self._hw.abort_capture()["stop_error"]
        if error or self._hw.status_fields()["running"]:
            raise RuntimeError(f"could not confirm RFSoC stop ({error or 'running'})")

    def _command(self, name, **args):
        hw = self._hw
        hw._send_packet(hw.host.instruction_packet(name, sequence=hw._next_sequence(), **args))

    def _load(self, samples):
        words = self._driver.pack_waveform_words(
            samples, samples_per_beat=self._hw.host.samples_per_beat)
        self._command("load_probe", sample_count=samples.size, word_count=words.size,
                      probe_words=words.tolist())
        status = self._hw.status_fields()
        if status["packet_error"] or not status["probe_loaded"]:
            raise RuntimeError(f"RFSoC probe load failed ({status})")

    def _mute(self):
        # STOP drops TVALID but the direct RFDC connection retains TDATA.
        # Replace the resident probe and clock a single zero beat through
        # both output registers. Only used after an opt-in duplex attempt.
        self._stop()
        width = self._hw.host.samples_per_beat
        self._load(np.zeros(width))
        # An RX alignment error can remain latched until the next capture.
        # It must not suppress the zero flush, even on a failed acquisition.
        self._command("configure", period_samples=width, capture_samples=width,
                      warmup_beats=0)
        try:
            self._command("source_start", max_source_beats=1)
            deadline = time.monotonic() + 0.25
            while True:
                status = self._hw.status_fields()
                if status["packet_error"] or status["command_error"] or status["stream_error"]:
                    raise RuntimeError(f"RFSoC zero replay failed ({status})")
                if status["source_lease_expired"]:
                    break
                if time.monotonic() >= deadline:
                    raise TimeoutError("RFSoC zero replay did not complete")
        finally:
            self._stop()

    def read(self):
        """Return signed int16 codes, with 14 significant bits left-aligned."""
        return self._capture(None)

    def tone(self, dac, bin, amplitude):
        """One finite real cosine on A (0) or B (1), in linear peak full scale."""
        if not self._allow_tx:
            raise PermissionError("transmit requires explicit allow_tx=True")
        if not isinstance(dac, Integral) or isinstance(dac, bool) or dac not in (0, 1):
            raise ValueError("dac must be 0 or 1")
        if (not isinstance(bin, Integral) or isinstance(bin, bool)
                or not 0 < bin < self.period // 2):
            raise ValueError("bin must be an integer from 1 to 4095")
        if (not isinstance(amplitude, Real) or isinstance(amplitude, bool)
                or not 0 < amplitude <= 1):
            raise ValueError("amplitude must be in (0, 1]")
        phase = (2 * np.pi * int(bin) / self.period) * np.arange(self.period)
        probe = (32767 * float(amplitude)) * np.cos(phase)
        return self._capture(1j * probe if dac == 0 else probe)

    def _capture(self, probe):
        hw = self._hw
        if hw is None:
            raise RuntimeError("use Capture in a with block")
        settings = dict(period_samples=self.period, capture_frames=1,
                        periods_per_frame=self.size // self.period, warmup_periods=2)
        try:
            if probe is None:
                hw.prepare_capture(**settings)
                result = hw.trigger_capture()
            else:
                # RayNet's built-in complex tone would energize both DACs.
                try:
                    self._load(probe)
                    acq = hw.configure_capture(**settings)
                    hw._arm_receive_set({"acquisition": acq, "baseband_mode": "duplex"},
                                        instruction="arm_duplex")
                    result = hw.trigger_capture()
                finally:
                    self._mute()
            return self._samples(result, probe is None)
        except BaseException:
            self._close()
            raise

    def _samples(self, result, receiver_only):
        geometry = result["geometry"]
        status = result["core_status"]
        if (not status["done"] or status["capture_only"] != receiver_only
                or geometry["layout"] != "sample_interleaved_rx0_iq_rx1_iq"
                or geometry["dtype"] != "<i2" or geometry["adc_significant_bits"] != 14
                or geometry["samples"] != self.size or geometry["sample_rate_hz"] != self.fs):
            raise RuntimeError("unexpected RFSoC record")
        raw = bytearray()
        with closing(self._hw.drain_capture(result["capture_id"], codec="none",
                                            timeout_s=10.0)) as stream:
            self._driver.capture_offload.read_chunk_stream(
                stream, on_chunk=lambda lane, offset, data: raw.extend(data))
        if len(raw) != 8 * self.size:
            raise RuntimeError("wrong RFSoC record length")
        # The four 14-bit ADC gearboxes sign-extend into i16 lanes D,C,B,A.
        data = np.frombuffer(raw, "<i2").reshape(self.size, 4).T[::-1]
        if data.min() < -8192 or data.max() > 8191:
            raise RuntimeError("ADC record exceeds signed 14-bit range")
        return np.left_shift(data, 2, order="C")
