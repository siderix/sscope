#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
"""sScope: decoupled 60 Hz DisplayPort compositor, fast float32 DSP, and native web trace API."""

import argparse
from contextlib import ExitStack
from dataclasses import asdict
from io import BytesIO
import json
from pathlib import Path
import signal
import struct
import sys
from threading import Event, Lock, Thread
import time

import numpy as np

from evdev_input import EvdevReader
from measure import (
    Controls, Demo, TraceHistory, VALID_GAINS, auto_scale_spectrum, clipped,
    compute_math, cursor_readout, effective_band, envelope, frequency_axis,
    merge_controls, nyquist_zone, scope_measurements, spectrum,
    spectrum_measurements, window,
)
from panel import (
    DOCK_H, DOCK_Y, InputController, RAIL_W, RAIL_X, SCREEN_H, SCREEN_W,
    SceneRenderer, TOP_H,
)
from pl_display import PlDisplayEncoder
from pl_rfsoc import PlCapture, SPEC_FFT_N
from rfsoc import Capture, require_sync
from canvas_sw import Canvas, blit_rect, draw_cursor
import vna


CURSOR_W, CURSOR_H = 18, 24


def png(frame):
    from PIL import Image
    out = BytesIO()
    image = Image.frombytes("RGB", frame.shape[::-1], frame.tobytes(), "raw", "BGR;16")
    image.save(out, "PNG", compress_level=1)
    return out.getvalue()


def _merge_y_bands(bands):
    """Coalesce overlapping [y0, y1) row ranges into minimal contiguous DMA flush intervals."""
    if not bands:
        return []
    ordered = sorted((max(0, y0), min(SCREEN_H, y1)) for y0, y1 in bands if y1 > y0)
    if not ordered:
        return []
    merged = [ordered[0]]
    for y0, y1 in ordered[1:]:
        py0, py1 = merged[-1]
        if y0 <= py1 + 2:
            merged[-1] = (py0, max(py1, y1))
        else:
            merged.append((y0, y1))
    return merged


class DisplayCompositor:
    """Multi-slot DRM framebuffer compositor with <0.15 ms cursor-only fast path & partial-row DMA flush."""

    def __init__(self, n_slots=3):
        self.n_slots = max(1, int(n_slots))
        self.slot_chrome = [-1] * self.n_slots
        self.slot_ui = [-1] * self.n_slots
        self.slot_dyn = [-1] * self.n_slots
        self.slot_cursor = [None] * self.n_slots
        self.cursor_only_flips = 0
        self.partial_flips = 0
        self.full_flips = 0

    def compose(self, page, slot, scene_buf, chrome_gen, ui_gen, dyn_gen, layout, pointer):
        """Update DRM page slot from cursor-free scene_buf and stamp pointer. Returns mode string."""
        slot = int(slot) % self.n_slots
        has_flush = hasattr(page, "flush")

        # Full chrome/layout rebuild: single native full-screen copy + cursor + full flush
        if self.slot_chrome[slot] != chrome_gen:
            blit_rect(page, scene_buf, 0, 0, SCREEN_W, SCREEN_H)
            if pointer is not None:
                draw_cursor(page, pointer[0], pointer[1])
            if has_flush:
                page.flush()
            self.slot_chrome[slot] = chrome_gen
            self.slot_ui[slot] = ui_gen
            self.slot_dyn[slot] = dyn_gen
            self.slot_cursor[slot] = pointer
            self.full_flips += 1
            return "full"

        y_bands = []

        def touch(x, y, w, h):
            y_bands.append((y, y + h))

        # 1. Erase previous pointer on this DRM slot from cursor-free scene_buf
        old_ptr = self.slot_cursor[slot]
        if old_ptr is not None:
            blit_rect(page, scene_buf, old_ptr[0], old_ptr[1], CURSOR_W, CURSOR_H)
            touch(old_ptr[0], old_ptr[1], CURSOR_W, CURSOR_H)

        # 2. Incremental button hover updates
        changed_scene = False
        if self.slot_ui[slot] != ui_gen:
            changed_scene = True
            ui_log = layout.get("ui_log", ())
            if ui_log and ui_log[0][0] <= self.slot_ui[slot] + 1:
                for g, rects in ui_log:
                    if g > self.slot_ui[slot]:
                        for r in rects:
                            blit_rect(page, scene_buf, *r)
                            touch(*r)
            else:
                # Fallback if slot lagged >12 UI hover events: sync interactive chrome strips
                for r in ((0, 0, SCREEN_W, TOP_H), (0, DOCK_Y, SCREEN_W, DOCK_H),
                          (RAIL_X, TOP_H, RAIL_W, SCREEN_H - TOP_H)):
                    blit_rect(page, scene_buf, *r)
                    touch(*r)
            self.slot_ui[slot] = ui_gen

        # 3. Incremental dynamic trace / telemetry / measurement regions
        if self.slot_dyn[slot] != dyn_gen:
            changed_scene = True
            for key in ("top_dyn", "plot", "meas"):
                r = layout[key]
                blit_rect(page, scene_buf, *r)
                touch(*r)
            self.slot_dyn[slot] = dyn_gen

        # 4. Stamp crisp native pointer on top
        if pointer is not None:
            draw_cursor(page, pointer[0], pointer[1])
            touch(pointer[0], pointer[1], CURSOR_W, CURSOR_H)
        self.slot_cursor[slot] = pointer

        # 5. Flush ONLY touched contiguous row bands (22x less CMA traffic for cursor-only flips!)
        if has_flush:
            for y0, y1 in _merge_y_bands(y_bands):
                page[y0:y1].flush()

        if changed_scene:
            self.partial_flips += 1
            return "partial"
        self.cursor_only_flips += 1
        return "cursor"


class Bench:
    """Single source of truth for acquisition, fast float32 DSP, DisplayPort HUD and web trace API."""

    READOUT_PERIOD_S = 0.25  # ~4 Hz numeric measurement readout damping

    def __init__(self, capture, network, controls, passband=None, *, render_dp=True, tx_enabled=False):
        self._renderer = SceneRenderer() if render_dp else None
        self.render_dp = bool(render_dp)
        self.tx_enabled = bool(tx_enabled)
        self.capture, self.network = capture, network
        self.source = (
            "DEMO" if isinstance(capture, Demo)
            else ("RFSOC 4X2 PL" if getattr(capture, "has_pl_engines", False) else "RFSOC 4X2")
        )
        self.lock = Lock()
        self.acq_wake = Event()
        self.passband = passband
        self.history = TraceHistory()
        self.raw = None
        self.page = None
        self.snapshot = None
        self.count = 0
        self.shown = None
        self.dsp_fps = 0.0
        self.readout_period_s = self.READOUT_PERIOD_S
        self._readout_meas = None
        self._readout_t = 0.0
        self._readout_key = None
        self._last_tick_t = None
        self._dirty = True
        self._force_trig = False
        self._last_ui = (None, None, None, True)
        self._last_spec_raw_id = None
        self._last_spec_freq = None
        self._last_spec_live = None
        self._last_scope_raw_id = None
        self._pl_reset_mask = 0xF
        self._pl_scope_reset = True
        self._pl_freeze_prev = (False, False, False, False)
        self._pl_spec_key = None
        self._pl_scope_key = None
        self._pl_spec_cache = None
        self._pl_scope_cache = None
        if passband is not None and capture is not None:
            controls = merge_controls(controls, {"nz": nyquist_zone(capture.fs, passband)})
        self.controls = controls
        self.configure({})

    @property
    def renderer(self):
        if self._renderer is None:
            self._renderer = SceneRenderer()
        return self._renderer

    @property
    def canvas(self):
        return self.renderer._plot_canvas

    @property
    def views(self):
        return (["spectrum", "scope", "xy"] if self.capture else []) + (["network"] if self.network else [])

    def configure(self, changes):
        with self.lock:
            upd = dict(changes)
            if self.passband is not None and self.capture is not None and "nz" in upd:
                upd["nz"] = nyquist_zone(self.capture.fs, self.passband)
            new = merge_controls(self.controls, upd)
            if new.view not in self.views:
                raise ValueError("mode requires an available data source")
            if self.capture is not None:
                n = min(self.capture.size, new.fft_size)
                frequency_axis(self.capture.fs, n, new, self.passband)
            if new != self.controls:
                self._dirty = True
                self.acq_wake.set()
            self.controls = new
            return new

    def action(self, name):
        """Execute a one-shot instrument command without polluting Controls."""
        with self.lock:
            if name == "reset_hold":
                ch = self.controls.channel
                self.history.reset_channel(ch)
                self._pl_reset_mask |= (1 << ch)
                if self.controls.ch_freeze[ch]:
                    fr = list(self.controls.ch_freeze)
                    fr[ch] = False
                    self.controls = merge_controls(self.controls, {"ch_freeze": tuple(fr)})
                self._last_spec_raw_id = None
                self._last_scope_raw_id = None
                self._dirty = True
            elif name in ("reset_all", "reset_stats"):
                self.history.reset()
                self._pl_reset_mask |= 0xF
                self._pl_scope_reset = True
                if any(self.controls.ch_freeze):
                    self.controls = merge_controls(self.controls, {"ch_freeze": (False, False, False, False)})
                self._last_spec_raw_id = None
                self._last_scope_raw_id = None
                self._dirty = True
            elif name == "force_trig":
                self._force_trig = True
                self._dirty = True
            elif name == "single":
                self.controls = merge_controls(
                    self.controls, {"run_mode": "single", "hold": False, "trig_mode": "single"})
                self._dirty = True
            elif name == "auto_scale":
                snap = self.snapshot
                if snap is not None:
                    c = self.controls
                    if c.view == "spectrum" and snap["spec_live"] is not None:
                        src = (snap["spec_avg"][c.channel]
                               if (c.avg_count > 1 and snap["spec_avg"] is not None)
                               else snap["spec_live"][c.channel])
                        ref_db, db_div = auto_scale_spectrum(src)
                        self.controls = merge_controls(c, {"ref_db": ref_db, "db_div": db_div})
                        self._dirty = True
                    elif c.view in ("scope", "xy") and snap["scope_samples"] is not None:
                        y = snap["scope_samples"][c.channel]
                        peak = max(float(np.max(np.abs(y))), 1e-4)
                        best_g = 1
                        for g in VALID_GAINS:
                            if 1.0 / g >= peak * 1.15:
                                best_g = g
                        gains = list(c.ch_gains)
                        offs = list(c.ch_offsets)
                        gains[c.channel] = best_g
                        offs[c.channel] = 0.0
                        self.controls = merge_controls(c, {"ch_gains": tuple(gains), "ch_offsets": tuple(offs)})
                        self._dirty = True
            elif name in ("peak_search", "next_peak"):
                snap = self.snapshot
                meas = snap.get("measurements") if snap else None
                peaks = meas.get("peaks") if isinstance(meas, dict) else None
                if peaks:
                    if name == "peak_search":
                        self.controls = merge_controls(self.controls, {"marker_a": peaks[0]["freq_hz"]})
                    else:
                        cur = self.controls.marker_a
                        freqs = [p["freq_hz"] for p in peaks]
                        if cur is None:
                            self.controls = merge_controls(self.controls, {"marker_a": freqs[0]})
                        else:
                            idx = min(range(len(freqs)), key=lambda i: abs(freqs[i] - cur))
                            nxt = freqs[(idx + 1) % len(freqs)]
                            self.controls = merge_controls(self.controls, {"marker_b": nxt})
                    self._dirty = True
            else:
                raise ValueError(f"unknown instrument action {name!r}")
            self.acq_wake.set()

    def tick(self, *, pointer=None, hover_id=None, tab=None, menu_open=True):
        with self.lock:
            config = self.controls
            dirty = self._dirty
            force = self._force_trig
            self._dirty = False
            self._force_trig = False
            ui_state = (pointer, hover_id, tab, bool(menu_open))
            ui_changed = ui_state != self._last_ui
            held = config.hold or config.run_mode == "stop"

        if (self.shown == config and not dirty and not force and not ui_changed
                and (held or config.view == "network")):
            return None

        raw = self.raw
        acquired = False
        use_pl = bool(getattr(self.capture, "has_pl_engines", False))
        pl_spec_mode = (use_pl and config.view == "spectrum" and config.fft_size == SPEC_FFT_N)
        pl_scope_mode = (
            use_pl and config.view == "scope" and config.math == "off"
            and config.span <= 8192 and sum(1 for x in config.channels if x) <= 1
        )
        if config.view != "network" and not (pl_spec_mode or pl_scope_mode) and (raw is None or not held or force):
            raw = self.capture.read()
            acquired = True

        source = self.source if config.view != "network" else self.network[2].upper()
        fs = self.capture.fs if self.capture else None
        trig_status = "FREE"
        clip = [False, False, False, False]
        spec_freq = spec_live = spec_avg = spec_max = spec_min = spec_hold = wf_row = None
        spec_hold_valid = (False, False, False, False)
        scope_samples = scope_min = scope_max = scope_math = None
        pl_dpx = pl_dpo = None
        pl_sweeps = 0
        meas = cur_ro = None
        next_controls = config

        if pl_spec_mode:
            enabled = tuple(sorted({i for i in range(4) if config.channels[i]} | {config.channel}))
            spec_key = (config.fft_size, config.window, config.left, config.right, config.nz, self.passband)
            if self._pl_spec_key != spec_key:
                self._pl_reset_mask |= 0xF
                self._pl_spec_key = spec_key
            if not held or force or self._pl_spec_cache is None or any(self._pl_reset_mask & (1 << i) for i in enabled):
                n_cols = 1536
                spec_live = np.full((4, n_cols), -150.0, dtype=np.float32)
                spec_max = np.full((4, n_cols), -150.0, dtype=np.float32)
                spec_min = np.full((4, n_cols), -150.0, dtype=np.float32)
                spec_avg = np.full((4, n_cols), -150.0, dtype=np.float32)
                spec_hold = np.full((4, n_cols), -150.0, dtype=np.float32)
                hold_valid = list(self._pl_freeze_prev)
                for i in enabled:
                    do_reset = bool(self._pl_reset_mask & (1 << i))
                    do_freeze = bool(config.ch_freeze[i] and not self._pl_freeze_prev[i])
                    pkt = self.capture.read_spec(
                        config, channel=i, passband=self.passband,
                        reset_ch=do_reset, freeze_latch=do_freeze,
                        emit_dpx=(i == config.channel), dpx_clear=do_reset, dpx_decay=True,
                        free_run=(len(enabled) == 1),
                    )
                    self._pl_reset_mask &= ~(1 << i)
                    spec_freq = pkt["freq_hz"]
                    spec_live[i] = pkt["live_db"]
                    spec_max[i] = pkt["max_db"]
                    spec_min[i] = pkt["min_db"]
                    spec_avg[i] = pkt["avg_db"]
                    spec_hold[i] = pkt["hold_db"]
                    if config.ch_freeze[i]:
                        hold_valid[i] = True
                    else:
                        hold_valid[i] = False
                    if i == config.channel:
                        pl_dpx = pkt["dpx"]
                        pl_sweeps = pkt["sweeps"]
                self._pl_freeze_prev = tuple(config.ch_freeze)
                spec_hold_valid = tuple(hold_valid)
                # Update waterfall ring buffer cleanly from PL active channel live columns
                _, _, _, wf_row = self.history.update_spectrum(
                    spec_key, spec_live, 1, config.channel, enabled=(config.channel,), freeze=config.ch_freeze)
                self._pl_spec_cache = (spec_freq, spec_live, spec_avg, spec_max, spec_min, spec_hold,
                                       spec_hold_valid, wf_row, pl_dpx, pl_sweeps)
                acquired = True
            else:
                (spec_freq, spec_live, spec_avg, spec_max, spec_min, spec_hold,
                 spec_hold_valid, wf_row, pl_dpx, pl_sweeps) = self._pl_spec_cache
            ch = config.channel
            if config.ch_live[ch]:
                active_spec = spec_live[ch]
            elif config.ch_avg_on[ch] and config.avg_count > 1:
                active_spec = spec_avg[ch]
            elif config.ch_max_hold[ch]:
                active_spec = spec_max[ch]
            elif config.ch_freeze[ch] and spec_hold_valid[ch]:
                active_spec = spec_hold[ch]
            elif config.ch_min_hold[ch]:
                active_spec = spec_min[ch]
            else:
                active_spec = spec_live[ch]
            meas = spectrum_measurements(
                spec_freq, active_spec, fs, SPEC_FFT_N, config.window, config.marker_a, config.marker_b)
            cur_ro = cursor_readout(config, fs, spec_freq)
            trig_status = "HOLD" if held else "LIVE"
            if config.run_mode == "single" and acquired:
                next_controls = merge_controls(config, {"run_mode": "stop", "hold": True})
        elif pl_scope_mode:
            ch = config.channel
            scope_key = (ch, config.span, config.h_pos)
            if self._pl_scope_key != scope_key:
                self._pl_scope_reset = True
                self._pl_scope_key = scope_key
            if not held or force or self._pl_scope_cache is None or self._pl_scope_reset:
                pkt = self.capture.read_scope(
                    config, channel=ch, force=force,
                    reset_persist=self._pl_scope_reset, emit_dpo=True, free_run=True,
                )
                self._pl_scope_reset = False
                n_cols = pkt["live"].size
                scope_samples = np.zeros((4, n_cols), dtype=np.float32)
                scope_min = np.zeros((4, n_cols), dtype=np.float32)
                scope_max = np.zeros((4, n_cols), dtype=np.float32)
                scope_samples[ch] = pkt["live"]
                scope_min[ch] = pkt["min"]
                scope_max[ch] = pkt["max"]
                trig_status = pkt["trig_status"]
                meas = pkt["measurements"]
                pl_dpo = pkt["dpo"]
                pl_sweeps = pkt["sweeps"]
                self._pl_scope_cache = (scope_samples, scope_min, scope_max, trig_status, meas, pl_dpo, pl_sweeps)
                acquired = True
                if config.run_mode == "single" and trig_status == "TRIG":
                    next_controls = merge_controls(config, {"run_mode": "stop", "hold": True})
            else:
                scope_samples, scope_min, scope_max, trig_status, meas, pl_dpo, pl_sweeps = self._pl_scope_cache
            cur_ro = cursor_readout(config, fs)
        elif config.view != "network" and raw is not None:
            clip = [bool(x) for x in clipped(raw)]
            raw_id = id(raw)
            if config.view == "spectrum":
                enabled = tuple(sorted({i for i in range(4) if config.channels[i]} | {config.channel}))
                spec_key = (config.fft_size, config.window, config.left, config.right,
                            config.nz, self.passband)
                need_spec = (
                    acquired
                    or self.history._spec_key != spec_key
                    or self._last_spec_raw_id != raw_id
                    or self._last_spec_live is None
                    or any(self.history._spec_ch_n[i] == 0 for i in enabled)
                )
                if need_spec:
                    spec_freq, spec_live = spectrum(
                        raw, fs, config, self.passband, channels=enabled, fast=True)
                    spec_avg, spec_max, spec_min, wf_row = self.history.update_spectrum(
                        spec_key, spec_live, config.avg_count, config.channel,
                        enabled=enabled, freeze=config.ch_freeze)
                    self._last_spec_raw_id = raw_id
                    self._last_spec_freq = spec_freq
                    self._last_spec_live = spec_live
                else:
                    spec_freq = self._last_spec_freq
                    spec_live = self._last_spec_live
                    self.history.sync_freeze(config.ch_freeze, spec_live, enabled)
                    if (config.avg_count > 1
                            and self.history.spec_avg_lin is not None
                            and all(self.history._spec_avg_n[i] > 0 for i in enabled)):
                        spec_avg = np.full(spec_live.shape, -150.0, dtype=np.float32)
                        for i in enabled:
                            spec_avg[i] = np.float32(10.0) * np.log10(
                                np.maximum(self.history.spec_avg_lin[i], np.float32(1e-20)))
                    else:
                        spec_avg = spec_live
                    spec_max = self.history.spec_max
                    spec_min = self.history.spec_min
                    wf_row = self.history.wf_buf[0] if self.history.wf_buf is not None else None
                spec_hold = self.history.spec_hold
                spec_hold_valid = tuple(self.history._spec_hold_set)
                ch = config.channel
                if config.ch_live[ch]:
                    active_spec = spec_live[ch]
                elif config.ch_avg_on[ch] and config.avg_count > 1 and spec_avg is not None:
                    active_spec = spec_avg[ch]
                elif config.ch_max_hold[ch] and spec_max is not None:
                    active_spec = spec_max[ch]
                elif config.ch_freeze[ch] and spec_hold is not None and spec_hold_valid[ch]:
                    active_spec = spec_hold[ch]
                elif config.ch_min_hold[ch] and spec_min is not None:
                    active_spec = spec_min[ch]
                else:
                    active_spec = spec_live[ch]
                meas = spectrum_measurements(
                    spec_freq, active_spec, fs, min(raw.shape[1], config.fft_size),
                    config.window, config.marker_a, config.marker_b)
                cur_ro = cursor_readout(config, fs, spec_freq)
                trig_status = "HOLD" if held else "LIVE"
                if config.run_mode == "single" and acquired:
                    next_controls = merge_controls(config, {"run_mode": "stop", "hold": True})
            else:
                samples, trig_status, _ = window(raw, config, force=force)
                scope_key = (config.span, config.h_pos)
                if trig_status == "WAIT" and self.history.last_scope is not None and self.history._scope_key == scope_key:
                    scope_samples = self.history.last_scope
                    scope_min = self.history.scope_min
                    scope_max = self.history.scope_max
                else:
                    if acquired or self.history._scope_key != scope_key or self._last_scope_raw_id != raw_id:
                        scope_samples, scope_min, scope_max = self.history.update_scope(
                            scope_key, samples, config.avg_count)
                        self._last_scope_raw_id = raw_id
                    else:
                        scope_samples = self.history.last_scope
                        scope_min = self.history.scope_min
                        scope_max = self.history.scope_max
                    if config.run_mode == "single" and trig_status == "TRIG":
                        next_controls = merge_controls(config, {"run_mode": "stop", "hold": True})
                scope_math = compute_math(scope_samples, config.math)
                meas = scope_measurements(scope_samples[config.channel], fs, fast=True)
                cur_ro = cursor_readout(config, fs)

        now = time.monotonic()
        if self._last_tick_t is not None and acquired:
            dt = now - self._last_tick_t
            if dt > 1e-4:
                inst = 1.0 / dt
                self.dsp_fps = inst if self.dsp_fps <= 0.0 else (0.8 * self.dsp_fps + 0.2 * inst)
        if acquired:
            self._last_tick_t = now

        # ~4 Hz numeric readout damping (instant refresh on control/marker/hold/single changes)
        ro_key = (
            next_controls.view, next_controls.channel, next_controls.fft_size, next_controls.window,
            next_controls.left, next_controls.right, next_controls.nz,
            next_controls.marker_a, next_controls.marker_b,
            next_controls.ch_live, next_controls.ch_max_hold, next_controls.ch_min_hold,
            next_controls.ch_freeze, next_controls.ch_avg_on,
        )
        if (self._readout_meas is None or meas is None or dirty or force or held
                or next_controls != config or ro_key != self._readout_key
                or (now - self._readout_t) >= self.readout_period_s):
            self._readout_meas = meas
            self._readout_t = now
            self._readout_key = ro_key

        next_count = self.count + 1
        snap = {
            "controls": next_controls,
            "source": source,
            "frame": next_count,
            "fs": fs,
            "passband": self.passband,
            "network": self.network,
            "trig_status": trig_status,
            "clipped": clip,
            "measurements": meas,
            "readout_measurements": self._readout_meas,
            "cursors_readout": cur_ro,
            "spec_freq": spec_freq,
            "spec_live": spec_live,
            "spec_avg": spec_avg,
            "spec_max": spec_max,
            "spec_min": spec_min,
            "spec_hold": spec_hold,
            "spec_hold_valid": spec_hold_valid,
            "wf_row": wf_row,
            "wf_buf": self.history.wf_buf,
            "wf_rows": self.history.wf_rows,
            "scope_samples": scope_samples,
            "scope_min": scope_min,
            "scope_max": scope_max,
            "scope_math": scope_math,
            "pl_dpx": pl_dpx,
            "pl_dpo": pl_dpo,
            "pl_sweeps": pl_sweeps,
        }

        frame = None
        if self.render_dp:
            buf, *_ = self.renderer.render(
                snap, views=self.views, hover_id=hover_id, tx_enabled=self.tx_enabled,
                tab=tab, menu_open=menu_open)
            frame = buf.copy()
            if pointer is not None:
                draw_cursor(frame, pointer[0], pointer[1])

        with self.lock:
            self.snapshot = snap
            self.page = frame
            self.shown = next_controls
            if next_controls != config and self.controls == config:
                self.controls = next_controls
            self.raw = raw
            self.count = next_count
            self._last_ui = ui_state
        return frame if self.render_dp else True

    def render_page(self):
        """Render 1080p RGB565 page on demand (used by /frame.png when running web-only)."""
        with self.lock:
            if self.page is not None:
                return self.page, self.count
            snap = self.snapshot
            number = self.count
        if snap is None:
            return None, number
        buf, *_ = self.renderer.render(snap, views=self.views, tx_enabled=self.tx_enabled)
        frame = buf.copy()
        with self.lock:
            if self.count == number:
                self.page = frame
        return frame, number

    def pack_trace(self, *, wf_full=False):
        """Pack the latest snapshot into compact binary framing [u32 json_len][json][arrays]."""
        with self.lock:
            snap = self.snapshot
            views = self.views
            tx_enabled = self.tx_enabled
            dsp_fps = self.dsp_fps
        if snap is None:
            return None, 0
        c = snap["controls"]
        blobs = []
        arrays = {}
        offset = 0

        def add_array(name, arr, dtype="<f4"):
            nonlocal offset
            a = np.ascontiguousarray(arr, dtype=dtype)
            pad = (-offset) & 3
            if pad:
                blobs.append(b"\x00" * pad)
                offset += pad
            raw_bytes = a.tobytes()
            arrays[name] = {
                "offset": offset,
                "length": int(a.size),
                "shape": list(a.shape),
                "dtype": "u8" if dtype == np.uint8 else "f32",
            }
            blobs.append(raw_bytes)
            offset += len(raw_bytes)

        band_info = None
        if snap["fs"] is not None:
            (lo, hi), nz, phys = effective_band(snap["fs"], c, snap["passband"])
            band_info = {"low_hz": lo, "high_hz": hi, "nz": nz, "physical_filter": phys}

        if c.view == "spectrum" and snap["spec_freq"] is not None:
            freq = snap["spec_freq"]
            enabled = [i for i in range(4) if c.channels[i]] or [c.channel]
            live = snap["spec_live"]
            avg = snap["spec_avg"]
            mx = snap["spec_max"]
            mn = snap["spec_min"]
            hld = snap.get("spec_hold")
            hld_ok = snap.get("spec_hold_valid", (False, False, False, False))

            def _spec_reduce(arr, mode="max", cols=1536):
                if arr.size <= cols:
                    return freq / 1e6, arr
                edges = np.linspace(0, arr.size, cols + 1, dtype=int)
                vals = (np.maximum.reduceat(arr, edges[:-1]) if mode == "max"
                        else np.minimum.reduceat(arr, edges[:-1]))
                mid = (edges[:-1] + edges[1:] - 1) // 2
                return freq[mid] / 1e6, vals

            f_mhz = None
            def _ensure_f(arr):
                nonlocal f_mhz
                fm, vals = _spec_reduce(arr, "max")
                if f_mhz is None:
                    f_mhz = fm
                    add_array("spec_f", f_mhz)
                return vals

            for i in enabled:
                if c.ch_live[i]:
                    add_array(f"spec{i}", _ensure_f(live[i]))
                if c.ch_avg_on[i] and c.avg_count > 1 and avg is not None:
                    add_array(f"spec{i}_avg", _ensure_f(avg[i]))
                if c.ch_max_hold[i] and mx is not None:
                    add_array(f"spec{i}_max", _ensure_f(mx[i]))
                if c.ch_min_hold[i] and mn is not None:
                    _, vn = _spec_reduce(mn[i], "min")
                    if f_mhz is None:
                        _ensure_f(live[i])
                    add_array(f"spec{i}_min", vn)
                if c.ch_freeze[i] and hld is not None and hld_ok[i]:
                    add_array(f"spec{i}_hold", _ensure_f(hld[i]))
            if f_mhz is None:
                _ensure_f(live[c.channel])
            if c.waterfall and snap["wf_buf"] is not None:
                bot, top = c.spec_bottom_db, c.ref_db
                span_db = max(top - bot, 1.0)
                if wf_full and snap["wf_rows"] > 0:
                    rows = snap["wf_buf"][:snap["wf_rows"]]
                    q = np.clip((rows - bot) * (255.0 / span_db), 0.0, 255.0).astype(np.uint8)
                    add_array("wf_full", q, dtype=np.uint8)
                elif snap["wf_row"] is not None:
                    q = np.clip((snap["wf_row"] - bot) * (255.0 / span_db), 0.0, 255.0).astype(np.uint8)
                    add_array("wf_row", q, dtype=np.uint8)
            if snap.get("pl_dpx") is not None:
                add_array("pl_dpx", snap["pl_dpx"], dtype=np.uint8)
        elif c.view == "scope" and snap["scope_samples"] is not None:
            samples = snap["scope_samples"]
            enabled = [i for i in range(4) if c.channels[i]] or [c.channel]
            n = samples.shape[1]
            trig_off = int(round(n * (0.5 + c.h_pos)))
            dt_ns = np.float32((float(c.span) / float(max(1, n))) * (1e9 / snap["fs"]))
            t_ns = (np.arange(n, dtype=np.float32) - trig_off) * dt_ns
            for i in enabled:
                idx, vals = envelope(samples[i], 1024)
                add_array(f"ch{i}_t", t_ns[idx])
                add_array(f"ch{i}", vals)
                if c.envelope_mode and snap["scope_min"] is not None:
                    imn, vmn = envelope(snap["scope_min"][i], 1024)
                    imx, vmx = envelope(snap["scope_max"][i], 1024)
                    add_array(f"ch{i}_min_t", t_ns[imn])
                    add_array(f"ch{i}_min", vmn)
                    add_array(f"ch{i}_max_t", t_ns[imx])
                    add_array(f"ch{i}_max", vmx)
            if snap["scope_math"] is not None:
                im, vm = envelope(snap["scope_math"], 1024)
                add_array("math_t", t_ns[im])
                add_array("math", vm)
            if snap.get("pl_dpo") is not None:
                add_array("pl_dpo", snap["pl_dpo"], dtype=np.uint8)
        elif c.view == "xy" and snap["scope_samples"] is not None:
            samples = snap["scope_samples"]
            xch, ych = c.xy_pair
            step = max(1, samples.shape[1] // 4096)
            add_array("xy_x", samples[xch, ::step])
            add_array("xy_y", samples[ych, ::step])
        elif c.view == "network" and snap["network"] is not None:
            freq, s, _ = snap["network"]
            add_array("net_f", freq / 1e6)
            for name, out_p, in_p in (("s11", 0, 0), ("s21", 1, 0), ("s12", 0, 1), ("s22", 1, 1)):
                v = s[:, out_p, in_p]
                add_array(name + "_db", 20 * np.log10(np.maximum(np.abs(v), 1e-10)))
                add_array(name + "_deg", np.angle(v, deg=True))

        meta = {
            "settings": asdict(c),
            "views": views,
            "source": snap["source"],
            "frame": snap["frame"],
            "fs": snap["fs"],
            "band": snap["passband"],
            "band_info": band_info,
            "trig_status": snap["trig_status"],
            "clipped": snap["clipped"],
            "measurements": snap["measurements"],
            "readout_measurements": snap.get("readout_measurements", snap["measurements"]),
            "cursors_readout": snap["cursors_readout"],
            "tx_enabled": tx_enabled,
            "wf_rows": snap["wf_rows"],
            "pl_sweeps": snap.get("pl_sweeps", 0),
            "dsp_fps": round(dsp_fps, 1),
            "arrays": arrays,
        }
        meta_bytes = json.dumps(meta, separators=(",", ":")).encode("utf-8")
        pad_meta = (-len(meta_bytes)) & 3
        if pad_meta:
            meta_bytes += b" " * pad_meta
        packet = struct.pack("<I", len(meta_bytes)) + meta_bytes + b"".join(blobs)
        return packet, snap["frame"]

    def export_csv(self):
        with self.lock:
            snap = self.snapshot
            raw = self.raw
        if snap is None:
            return None
        c = snap["controls"]
        lines = [f"# sScope export view={c.view} source={snap['source']} frame={snap['frame']} fs={snap['fs']}"]
        if c.view == "spectrum" and snap["spec_freq"] is not None:
            if raw is not None and c.avg_count == 1:
                freq_hz, live = spectrum(raw, snap["fs"], c, snap["passband"], fast=False)
                freq = freq_hz / 1e6
            else:
                freq = snap["spec_freq"] / 1e6
                live = snap["spec_avg"] if (c.avg_count > 1 and snap["spec_avg"] is not None) else snap["spec_live"]
            hdr = ["freq_MHz", "CH1_dBFS", "CH2_dBFS", "CH3_dBFS", "CH4_dBFS"]
            cols = [freq, live[0], live[1], live[2], live[3]]
            for i in range(4):
                if c.ch_max_hold[i] and snap["spec_max"] is not None:
                    hdr.append(f"CH{i + 1}_max_dBFS")
                    cols.append(snap["spec_max"][i])
                if c.ch_min_hold[i] and snap["spec_min"] is not None:
                    hdr.append(f"CH{i + 1}_min_dBFS")
                    cols.append(snap["spec_min"][i])
            lines.append(",".join(hdr))
            for row in zip(*cols):
                lines.append(",".join(f"{float(v):.6f}" for v in row))
        elif c.view in ("scope", "xy") and snap["scope_samples"] is not None:
            s = snap["scope_samples"]
            n = s.shape[1]
            trig_off = int(round(n * (0.5 + c.h_pos)))
            t_ns = (np.arange(n) - trig_off) * (1e9 / snap["fs"])
            lines.append("time_ns,CH1_FS,CH2_FS,CH3_FS,CH4_FS")
            for k in range(n):
                lines.append(f"{t_ns[k]:.4f},{s[0, k]:.6f},{s[1, k]:.6f},{s[2, k]:.6f},{s[3, k]:.6f}")
        else:
            return None
        return "\n".join(lines) + "\n"


def web(bench):
    from flask import Flask, Response, abort, jsonify, request, send_from_directory
    app = Flask(__name__, static_folder=None)
    app.config["MAX_CONTENT_LENGTH"] = 4096

    @app.get("/")
    def index():
        return send_from_directory(app.root_path, "index.html")

    @app.route("/controls", methods=["GET", "POST"])
    def controls():
        if request.method == "POST":
            changes = request.get_json()
            if not isinstance(changes, dict):
                abort(400)
            try:
                action = changes.get("action")
                rest = {k: v for k, v in changes.items() if k != "action"}
                if rest:
                    bench.configure(rest)
                if action is not None:
                    bench.action(action)
            except (ValueError, TypeError, OverflowError):
                abort(400)
        with bench.lock:
            trig_st = bench.snapshot["trig_status"] if bench.snapshot else "IDLE"
            return jsonify(
                settings=asdict(bench.controls), views=bench.views, frame=bench.count,
                fs=bench.capture.fs if bench.capture else None, band=bench.passband,
                source=bench.source if bench.capture else bench.network[2].upper(),
                trig_status=trig_st, tx_enabled=bench.tx_enabled,
                dsp_fps=round(bench.dsp_fps, 1))

    @app.get("/api/trace")
    def api_trace():
        wf_full = request.args.get("wf_full") == "1"
        with bench.lock:
            number = bench.count
            has_snap = bench.snapshot is not None
        if not has_snap:
            abort(503)
        if not wf_full and request.if_none_match.contains(str(number)):
            return Response(status=304)
        packet, number = bench.pack_trace(wf_full=wf_full)
        if packet is None:
            abort(503)
        resp = Response(packet, mimetype="application/octet-stream")
        resp.set_etag(str(number))
        resp.cache_control.no_cache = True
        return resp

    @app.get("/api/export.csv")
    def export_csv():
        body = bench.export_csv()
        if body is None:
            abort(404)
        return Response(body, mimetype="text/csv",
                        headers={"Content-Disposition": "attachment; filename=sscope.csv"})

    @app.get("/frame.png")
    def page():
        frame, number = bench.render_page()
        if frame is None:
            abort(503)
        if request.if_none_match.contains(str(number)):
            return Response(status=304)
        response = Response(png(frame), mimetype="image/png")
        response.set_etag(str(number))
        response.cache_control.no_cache = True
        return response

    @app.get("/capture.npy")
    def capture():
        with bench.lock:
            record = bench.raw
        if record is None:
            abort(404)
        out = BytesIO()
        np.save(out, record, allow_pickle=False)
        return Response(out.getvalue(), mimetype="application/octet-stream",
                        headers={"Content-Disposition": "attachment; filename=sscope.npy"})

    @app.get("/network.s2p")
    def network():
        if not bench.network:
            abort(404)
        f, s, mode = bench.network
        return Response(vna.touchstone(f, s, source=mode), mimetype="text/plain",
                        headers={"Content-Disposition": f"attachment; filename={mode}.s2p"})

    return app


def serve(stack, bench, host, port):
    from werkzeug.serving import make_server
    server = make_server(host, port, web(bench), threaded=True)
    thread = Thread(target=server.serve_forever, daemon=True)
    thread.start()
    stack.callback(server.server_close)
    stack.callback(thread.join)
    stack.callback(server.shutdown)
    print(f"Flask development server http://{host}:{server.server_port}/", flush=True)


def _run_dp_pipeline(args, bench, display, evdev, stop):
    """Decoupled 60 Hz DisplayPort pipeline (hardware `sscope_display_pl` on RFSoC 4x2, SW fallback for --demo)."""
    if getattr(bench.capture, "has_pl_display", False):
        _run_pl_dp_pipeline(args, bench, display, evdev, stop)
        return
    controller = InputController()
    renderer = SceneRenderer()
    compositor = DisplayCompositor(len(display.frames))

    scene_wake = Event()
    dp_wake = Event()
    state_lock = Lock()
    # Shared UI + published scene state (lock held for microseconds only!)
    ui_state = {"hover_id": None, "tab": controller.active_tab(bench.controls.view), "menu_open": True}
    published = {
        "scene": None,      # (buf, chrome_gen, ui_gen, dyn_gen, layout)
        "reader_pin": -1,   # buf_idx pinned by Main Thread during blit
        "scene_ms": 0.0,
        "dp_fps": 0.0,
    }
    errors = []

    def acq_loop():
        period = 1.0 / max(args.fps, 1.0)
        try:
            while not stop.is_set():
                if args.frames and bench.count >= args.frames:
                    break
                t0 = time.monotonic()
                bench.acq_wake.clear()
                res = bench.tick()
                if res is not None:
                    scene_wake.set()
                    if args.frames and bench.count >= args.frames:
                        break
                wait_s = max(0.002, period - (time.monotonic() - t0))
                bench.acq_wake.wait(wait_s)
        except Exception as err:
            errors.append(err)
            stop.set()
            scene_wake.set()
            dp_wake.set()

    def scene_loop():
        last_key = None
        last_ui_sig = None
        last_trace_t = 0.0
        wait_next = 0.05
        try:
            while not stop.is_set():
                scene_wake.wait(wait_next)
                scene_wake.clear()
                wait_next = 0.05
                if stop.is_set():
                    break
                with bench.lock:
                    snap = bench.snapshot
                    dsp_fps = bench.dsp_fps
                if snap is None:
                    continue
                with state_lock:
                    h_id = ui_state["hover_id"]
                    tab = ui_state["tab"]
                    menu_open = ui_state["menu_open"]
                    pin = published["reader_pin"]
                    dp_fps = published["dp_fps"]
                ui_sig = (snap["controls"], h_id, tab, menu_open)
                key = (id(snap), h_id, tab, menu_open)
                if key == last_key:
                    continue
                # Throttle ONLY routine live trace refreshes by display_hz; UI/hover/control edits are immediate!
                now = time.monotonic()
                if ui_sig == last_ui_sig and last_trace_t > 0.0:
                    min_dt = 1.0 / max(1, snap["controls"].display_hz)
                    rem = min_dt - (now - last_trace_t)
                    if rem > 0.001:
                        wait_next = min(rem, 0.05)
                        continue
                t0 = time.monotonic()
                scene = renderer.render(
                    snap, views=bench.views, hover_id=h_id, tx_enabled=bench.tx_enabled,
                    tab=tab, menu_open=menu_open, dp_fps=dp_fps, dsp_fps=dsp_fps, pinned_idx=pin)
                ms = (time.monotonic() - t0) * 1000.0
                last_key = key
                if ui_sig == last_ui_sig or last_trace_t == 0.0:
                    last_trace_t = t0
                last_ui_sig = ui_sig
                with state_lock:
                    published["scene"] = scene
                    published["scene_ms"] = ms
                dp_wake.set()
        except Exception as err:
            errors.append(err)
            stop.set()
            dp_wake.set()

    # Kick off initial acquisition synchronously so first frame appears immediately
    bench.tick()
    scene_wake.set()

    t_acq = Thread(target=acq_loop, name="sscope-acq", daemon=True)
    t_scene = Thread(target=scene_loop, name="sscope-scene", daemon=True)
    t_acq.start()
    t_scene.start()

    flips = 0
    presented = None
    last_stamp = None
    fps_win = None  # (flip_count, stamp_us)
    try:
        while not stop.is_set():
            # Drain all queued evdev events non-blockingly for zero pointer queue lag
            ui_dirty = False
            for ev in evdev.poll():
                kind = controller.handle_event(bench, ev)
                if kind == "ctrl":
                    ui_dirty = True
                    bench.acq_wake.set()
                    scene_wake.set()
                elif kind == "ui":
                    ui_dirty = True
            if ui_dirty:
                with state_lock:
                    ui_state["hover_id"] = controller.hover_id
                    ui_state["tab"] = controller.active_tab(bench.controls.view)
                    ui_state["menu_open"] = controller.menu_open
                scene_wake.set()

            ptr = controller.pointer if evdev.seen_pointer else None
            with state_lock:
                scene = published["scene"]
                if scene is not None:
                    buf, c_gen, u_gen, d_gen, layout = scene
                    gen_sig = (c_gen, u_gen, d_gen)
                    need_flip = (gen_sig, ptr) != presented
                    if need_flip:
                        published["reader_pin"] = layout["buf_idx"]
                else:
                    need_flip = False

            if need_flip:
                try:
                    slot = display.submitted % len(display.frames)
                    compositor.compose(display.page, slot, buf, c_gen, u_gen, d_gen, layout, ptr)
                finally:
                    with state_lock:
                        published["reader_pin"] = -1
                display.submit()
                seq, stamp = display.wait()
                flips += 1
                presented = (gen_sig, ptr)
                if fps_win is None:
                    fps_win = (flips, stamp)
                elif stamp > fps_win[1]:
                    dt_us = stamp - fps_win[1]
                    if dt_us >= 250_000:
                        dp_fps = (flips - fps_win[0]) * 1_000_000.0 / dt_us
                        with state_lock:
                            published["dp_fps"] = dp_fps
                        fps_win = (flips, stamp)
                if flips == 1 or flips % 60 == 0:
                    with state_lock:
                        s_ms = published["scene_ms"]
                        dp_f = published["dp_fps"]
                    print(f"DP frame {flips} vblank {seq} at {stamp} us "
                          f"(dp_fps={dp_f:.1f} dsp_fps={bench.dsp_fps:.1f} scene_ms={s_ms:.1f})",
                          flush=True)
                if args.frames and bench.count >= args.frames and flips >= args.frames:
                    return
            else:
                dp_wake.wait(0.004)
                dp_wake.clear()
                if args.frames and bench.count >= args.frames and flips >= 1:
                    return
    finally:
        stop.set()
        bench.acq_wake.set()
        scene_wake.set()
        dp_wake.set()
        t_acq.join(timeout=3.0)
        t_scene.join(timeout=3.0)
        if errors:
            raise errors[0]


def _run_pl_dp_pipeline(args, bench, display, evdev, stop):
    """Hardware PL 1080p60 DisplayPort loop using `sscope_display_pl` -> `disp_datamover` -> HP2 DDR4.

    0% ARM pixel rendering and 0% 4 MiB framebuffer cache flushes: Thread A runs PL RF
    acquisition (`sscope_spec_pl`/`sscope_scope_pl`), while Main encodes compact command
    packets (~1-20 KB) into `sscope_display_pl` targeting each DRM PRIME CMA page directly.
    """
    controller = InputController()
    encoder = PlDisplayEncoder()
    dp_wake = Event()
    errors = []

    def acq_loop():
        period = 1.0 / max(args.fps, 1.0)
        try:
            while not stop.is_set():
                if args.frames and bench.count >= args.frames:
                    break
                t0 = time.monotonic()
                bench.acq_wake.clear()
                res = bench.tick()
                if res is not None:
                    dp_wake.set()
                    if args.frames and bench.count >= args.frames:
                        break
                wait_s = max(0.002, period - (time.monotonic() - t0))
                bench.acq_wake.wait(wait_s)
        except Exception as err:
            errors.append(err)
            stop.set()
            dp_wake.set()

    bench.tick()
    t_acq = Thread(target=acq_loop, name="sscope-acq", daemon=True)
    t_acq.start()

    flips = 0
    dp_fps = 0.0
    fps_win = None
    presented = None
    try:
        while not stop.is_set():
            ui_dirty = False
            for ev in evdev.poll():
                kind = controller.handle_event(bench, ev)
                if kind == "ctrl":
                    ui_dirty = True
                    bench.acq_wake.set()
                elif kind in ("ui", "move"):
                    ui_dirty = True

            ptr = controller.pointer if evdev.seen_pointer else None
            tab = controller.active_tab(bench.controls.view)
            with bench.lock:
                snap = bench.snapshot
                dsp_fps = bench.dsp_fps
            if snap is None:
                dp_wake.wait(0.005)
                dp_wake.clear()
                continue

            sig = (id(snap), controller.hover_id, tab, controller.menu_open, ptr)
            if sig != presented or ui_dirty:
                page = display.page
                fb_phys = int(page.physical_address)
                t0 = time.monotonic()
                cmd_words = encoder.encode_frame(
                    snap,
                    fb_phys_addr=fb_phys,
                    views=bench.views,
                    pointer=ptr,
                    hover_id=controller.hover_id,
                    tx_enabled=bench.tx_enabled,
                    tab=tab,
                    menu_open=controller.menu_open,
                    dp_fps=dp_fps,
                    dsp_fps=dsp_fps,
                )
                bench.capture.render_display(cmd_words)
                pl_ms = (time.monotonic() - t0) * 1000.0
                display.submit()
                seq, stamp = display.wait()
                flips += 1
                presented = sig
                if fps_win is None:
                    fps_win = (flips, stamp)
                elif stamp > fps_win[1]:
                    dt_us = stamp - fps_win[1]
                    if dt_us >= 250_000:
                        dp_fps = (flips - fps_win[0]) * 1_000_000.0 / dt_us
                        fps_win = (flips, stamp)
                if flips == 1 or flips % 60 == 0:
                    print(
                        f"PL-DP frame {flips} vblank {seq} at {stamp} us "
                        f"(dp_fps={dp_fps:.1f} dsp_fps={dsp_fps:.1f} pl_ms={pl_ms:.2f} words={cmd_words.size})",
                        flush=True,
                    )
                if args.frames and bench.count >= args.frames and flips >= args.frames:
                    return
            else:
                dp_wake.wait(0.004)
                dp_wake.clear()
                if args.frames and bench.count >= args.frames and flips >= 1:
                    return
    finally:
        stop.set()
        bench.acq_wake.set()
        dp_wake.set()
        t_acq.join(timeout=3.0)
        if errors:
            raise errors[0]


def run(args):
    stop = Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    with ExitStack() as stack:
        capture, network = None, None
        if args.demo:
            capture = Demo()
            network = (*vna.demo(), "demo")
        elif args.raw:
            network = (*vna.load_raw(args.raw), "raw")
        elif args.pl_bit:
            capture = stack.enter_context(PlCapture(args.pl_bit, allow_tx=args.allow_tx))
            if args.sweep:
                start, end = args.sweep
                network = (*capture.vna_sweep(start * 1e6, end * 1e6, args.points, args.amplitude,
                                              averages=args.averages), "raw")
        else:
            require_sync()
            capture = stack.enter_context(Capture(args.package, args.runtime, allow_tx=args.allow_tx))
            if args.sweep:
                start, end = args.sweep
                network = (*vna.sweep(capture, start * 1e6, end * 1e6, args.points, args.amplitude,
                                      averages=args.averages), "raw")
        if args.solt:
            f, s, _ = network
            network = f, vna.calibrate(f, s, args.solt), "solt"
        view = args.view or ("network" if args.raw or args.sweep else "spectrum")
        band = tuple(x * 1e6 for x in args.passband_mhz) if args.passband_mhz else None
        # Decoupled DP pipeline renders on Thread B, so Bench itself runs render_dp=False!
        bench = Bench(capture, network, Controls(view=view), band,
                      render_dp=False, tx_enabled=bool(args.allow_tx))
        display = None
        evdev = None
        if args.dp:
            from dp_display import Display
            display = Display(stack)
            evdev = stack.enter_context(EvdevReader())
        if not args.no_http:
            serve(stack, bench, args.host, args.port)
        if args.records:
            records = np.lib.format.open_memmap(args.records, mode="w+", dtype="<i2",
                                                 shape=(args.records_count, 4, capture.size))
            for i in range(len(records)):
                if stop.is_set():
                    return
                records[i] = capture.read()
            records.flush()
            print(f"Recorded {len(records)} simultaneous captures of {capture.size} samples", flush=True)
        if display is not None:
            _run_dp_pipeline(args, bench, display, evdev, stop)
            return
        while not stop.is_set():
            began = time.monotonic()
            bench.acq_wake.clear()
            result = bench.tick()
            if result is not None and args.frames and bench.count >= args.frames:
                return
            bench.acq_wake.wait(max(0.005, 1 / args.fps - (time.monotonic() - began)))


def parse(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument("--demo", action="store_true", help="synthetic data only")
    mode.add_argument("--package", type=Path, help="RayNet network_analyzer_2t2r build directory")
    mode.add_argument("--pl-bit", type=Path, help="standalone Siderix sscope_rfsoc4x2.bit PL bitstream")
    mode.add_argument("--raw", type=Path, help="offline raw sScope Touchstone measurement")
    p.add_argument("--runtime", type=Path, help="RayNet source tree for --package")
    p.add_argument("--view", choices=("spectrum", "scope", "xy", "network"))
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=5000)
    p.add_argument("--no-http", action="store_true")
    p.add_argument("--dp", action="store_true")
    p.add_argument("--fps", type=float, default=30)
    p.add_argument("--frames", type=int, help="exit after this many new frames")
    p.add_argument("--passband-mhz", type=float, nargs=2, metavar=("LOW", "HIGH"),
                   help="known exterior analog filter band wholly within one Nyquist zone")
    p.add_argument("--records", type=Path, help="new output .npy for simultaneous A-D records")
    p.add_argument("--records-count", type=int, default=32)
    p.add_argument("--sweep", type=float, nargs=2, metavar=("START_MHZ", "STOP_MHZ"))
    p.add_argument("--points", type=int, default=101)
    p.add_argument("--averages", type=int, default=1)
    p.add_argument("--amplitude", type=float, help="DAC tone as a fraction of full scale")
    p.add_argument("--allow-tx", action="store_true", help="enable local two-port sweeps on a wired bench")
    p.add_argument("--solt", type=Path, help="directory of SOLT standards")
    a = p.parse_args(argv)
    if bool(a.package) != bool(a.runtime):
        p.error("--package and --runtime must be given together")
    live_hw = bool(a.package or a.pl_bit)
    if live_hw and a.view == "network" and not a.sweep:
        p.error("network view needs a sweep, raw measurement or demo")
    if a.raw and a.view not in (None, "network"):
        p.error("an offline sweep only supports network view")
    if a.no_http and not a.dp:
        p.error("select a display output")
    if not 0 < a.fps <= 60 or (a.frames is not None and a.frames < 1):
        p.error("invalid frame rate or count")
    if a.records and (a.raw or a.records.exists() or not 1 <= a.records_count <= 1024):
        p.error("recording requires a live or demo input, a new file and 1 to 1024 records")
    if a.sweep or a.allow_tx or a.amplitude is not None:
        if not (live_hw and a.sweep and a.allow_tx and a.amplitude and 0 < a.amplitude <= 1):
            p.error("transmission needs --package or --pl-bit, --sweep, --amplitude and --allow-tx")
        if a.package:
            try:
                vna._grid(Capture, a.sweep[0] * 1e6, a.sweep[1] * 1e6, a.points)
            except ValueError as err:
                p.error(str(err))
        else:
            if not (0.1 <= a.sweep[0] < a.sweep[1] <= 0.49 * PlCapture.vna_fs / 1e6):
                p.error(f"PL VNA sweep must be within 0.1..{0.49 * PlCapture.vna_fs / 1e6:.2f} MHz")
            if a.points < 2:
                p.error("points must be >= 2")
        if a.averages < 1:
            p.error("averages must be a positive integer")
    if a.solt and not (a.sweep or a.raw):
        p.error("calibration requires a sweep or raw measurement")
    if a.passband_mhz:
        if not live_hw:
            p.error("a physical filter can only be specified on a live receiver")
        try:
            frequency_axis(Capture.fs, Capture.capacity, Controls(), tuple(x * 1e6 for x in a.passband_mhz))
        except ValueError as err:
            p.error(str(err))
    return a


if __name__ == "__main__":
    run(parse())
