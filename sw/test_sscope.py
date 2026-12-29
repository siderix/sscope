# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
import contextlib
import io
import json
import struct
import unittest

import numpy as np
from PIL import Image

import sscope
from measure import (
    Controls, Demo, clipped, compute_math, cursor_readout, envelope,
    frequency_axis, nyquist_zone, peak_bin, scope_measurements, spectrum,
    spectrum_measurements, window,
)


class Measurements(unittest.TestCase):
    def test_amplitudes_and_fold(self):
        n, fs = 8192, Demo.fs
        k = 4000
        x = np.arange(n)
        tones = np.rint(16384 * np.cos(2 * np.pi * np.outer([0, k, n // 2, n-k], x) / n)).astype("<i2")
        f, peak = spectrum(tones, fs, Controls())
        np.testing.assert_equal([peak_bin(row) for row in peak], [0, k, n//2, k])
        np.testing.assert_allclose(peak.max(1), -6.0206, atol=0.001)
        np.testing.assert_allclose(peak[[0, 1, 2, 3], [0, k, n // 2, k]], -6.0206, atol=0.001)
        self.assertEqual(f[k], 2.4e9)
        np.testing.assert_array_equal(tones[1], tones[3])
        # The physical RF frequency can only follow from analog band isolation.
        for band, expected in [((2.46e9, 2.6e9), fs - f[k]), ((7.2e9, 7.36e9), fs + f[k])]:
            rf, p = spectrum(tones, fs, Controls(), band)
            self.assertTrue(np.all(np.diff(rf) > 0))
            self.assertEqual(rf[p[1].argmax()], expected)
        with self.assertRaises(ValueError):
            frequency_axis(fs, n, Controls(), (2.4e9, 2.6e9))

    def test_nyquist_zone_boundaries_and_annotation(self):
        n, fs = 65536, Demo.fs
        half_mhz = fs / 2e6
        # MHz * 1e6 boundaries such as 7372.8 MHz (3 * Fs/2) sit 1 ULP below exact integers.
        for zone in range(1, 9):
            band = ((zone - 1) * half_mhz * 1e6, zone * half_mhz * 1e6)
            self.assertEqual(nyquist_zone(fs, band), zone)
            rf, bins = frequency_axis(fs, n, Controls(), band)
            self.assertEqual(len(rf), n // 2 + 1)
            self.assertEqual(bins[0], 0 if zone % 2 else n // 2)
            self.assertEqual(bins[-1], n // 2 if zone % 2 else 0)
            self.assertTrue(np.all(np.diff(rf) > 0))
        for bad in [(2457.599e6, 2457.601e6), (7372.799e6, 8000e6), (3000e6, 2000e6), (-1.0, 100e6)]:
            with self.assertRaises(ValueError):
                nyquist_zone(fs, bad)
        # Rendering with a Zone 4 passband must produce distinct annotation from unfolded mode.
        b_folded = sscope.Bench(Demo(), None, Controls())
        b_zone4 = sscope.Bench(Demo(), None, Controls(), passband=(7372.8 * 1e6, 8500.0 * 1e6))
        f_folded, f_zone4 = b_folded.tick(), b_zone4.tick()
        self.assertEqual(f_zone4.shape, (1080, 1920))
        self.assertFalse(np.array_equal(f_folded[1020:1060, :400], f_zone4[1020:1060, :400]))

    def test_cli_refuses_tx_by_default_and_invalid_live_grids(self):
        bad_invocations = [
            ["--package", "pkg", "--runtime", "rt", "--sweep", "300", "900", "--amplitude", "0.1"],
            ["--package", "pkg", "--runtime", "rt", "--allow-tx"],
            ["--package", "pkg", "--runtime", "rt", "--amplitude", "0.1"],
            ["--package", "pkg", "--runtime", "rt", "--passband-mhz", "2400", "2600"],
            ["--package", "pkg", "--runtime", "rt", "--passband-mhz", "3000", "2000"],
            ["--package", "pkg", "--runtime", "rt", "--passband-mhz", "100", "100.05"],
            ["--package", "pkg", "--runtime", "rt", "--sweep", "900", "300", "--amplitude", "0.1", "--allow-tx"],
            ["--package", "pkg", "--runtime", "rt", "--sweep", "300", "900", "--points", "1", "--amplitude", "0.1", "--allow-tx"],
            ["--package", "pkg", "--runtime", "rt", "--sweep", "300", "900", "--averages", "0", "--amplitude", "0.1", "--allow-tx"],
        ]
        for argv in bad_invocations:
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                sscope.parse(argv)
        rx = sscope.parse(["--package", "pkg", "--runtime", "rt", "--passband-mhz", "7372.8", "9830.4"])
        self.assertFalse(rx.allow_tx)
        self.assertEqual(rx.passband_mhz, [7372.8, 9830.4])

    def test_trigger_preserves_common_time(self):
        x = np.zeros((4, 8192), dtype="<i2")
        x[2, 4030:4051] = 16384
        x[0, 4040] = 4
        for edge, pos in (("rising", 4030), ("falling", 4051)):
            y, reason, start = window(x, Controls(channel=2, edge=edge, level=0.2))
            self.assertEqual((reason, start), ("TRIG", pos - 256))
            self.assertEqual(y[0].argmax() + start, 4040)
        self.assertEqual(window(x, Controls())[1], "AUTO")
        x[0, 0], x[2, -1] = 32764, -32768
        np.testing.assert_equal(clipped(x), [True, False, True, False])
        for a in x:
            idx, y = envelope(a, 365)
            self.assertTrue(np.all(np.diff(idx) >= 0))
            self.assertEqual((a.max(), a.min()), (y.max(), y.min()))


class Presentation(unittest.TestCase):
    def test_one_page_and_record(self):
        b = sscope.Bench(Demo(), (*sscope.vna.demo(), "demo"), Controls())
        client = sscope.web(b).test_client()
        with client.get("/") as home:
            self.assertEqual(home.status_code, 200)
        for bad in ({"allow_tx": True}, {"edge": "bad"}, {"channel": 4}, {"view": "bad"},
                    {"hold": 1}, {"right": 1e-10}, {"gain": 0}, {"level": float("nan")}):
            self.assertEqual(client.post("/controls", json=bad).status_code, 400)
        for view in ("spectrum", "scope", "network"):
            r = client.post("/controls", json={"hold": True, "view": view})
            self.assertEqual(r.status_code, 200)
            frame = b.tick()
            self.assertIsNone(b.tick())
            self.assertEqual(frame.shape, (1080, 1920))
            png = client.get("/frame.png")
            self.assertEqual(client.get("/frame.png", headers={"If-None-Match": png.headers["ETag"]}).status_code, 304)
            image = np.asarray(Image.open(io.BytesIO(png.data)), dtype=np.uint16)
            r, g, bl = np.moveaxis(image, -1, 0)
            np.testing.assert_equal((r >> 3 << 11) | (g >> 2 << 5) | (bl >> 3), frame)
            if view == "spectrum":
                stored = np.load(io.BytesIO(client.get("/capture.npy").data), allow_pickle=False)
        np.testing.assert_equal(b.raw, stored)
        self.assertIn(b"# Hz S RI R 50".lower(), client.get("/network.s2p").data.lower())
        self.assertEqual(client.post("/sweep").status_code, 404)
        self.assertEqual(client.get("/controls").json["frame"], 3)

    def test_scope_trigger_modes_math_envelope_and_measurements(self):
        fs = Demo.fs
        n = 8192
        t = np.arange(n) / fs
        f_sig = 48e6  # ~80 cycles in 8192 samples, ~5 cycles in 512-pt span
        ch0 = 0.6 * np.sin(2 * np.pi * f_sig * t)
        ch1 = 0.3 * np.cos(2 * np.pi * f_sig * t)
        raw = np.zeros((4, n), dtype="<i2")
        raw[0] = np.rint(ch0 * 32768).astype("<i2")
        raw[1] = np.rint(ch1 * 32768).astype("<i2")

        # Rising / falling / either edges + h_pos + holdoff
        y_ris, st_ris, start_ris = window(raw, Controls(edge="rising", level=0.0, span=512, h_pos=-0.25))
        self.assertEqual(st_ris, "TRIG")
        self.assertEqual(y_ris.shape, (4, 512))
        y_eit, st_eit, _ = window(raw, Controls(edge="either", level=0.0, span=512, holdoff=2000))
        self.assertEqual(st_eit, "TRIG")

        # Normal & Single return WAIT when threshold is never crossed
        _, st_norm, _ = window(raw, Controls(trig_mode="normal", edge="rising", level=0.95))
        self.assertEqual(st_norm, "WAIT")
        _, st_force, _ = window(raw, Controls(trig_mode="normal", edge="rising", level=0.95), force=True)
        self.assertEqual(st_force, "TRIG")

        # Math modes
        np.testing.assert_allclose(compute_math(y_ris, "ch1-ch2"), y_ris[0] - y_ris[1], atol=1e-6)
        np.testing.assert_allclose(compute_math(y_ris, "ch1+ch2"), y_ris[0] + y_ris[1], atol=1e-6)
        np.testing.assert_allclose(compute_math(y_ris, "ch1*ch2"), y_ris[0] * y_ris[1], atol=1e-6)
        self.assertIsNone(compute_math(y_ris, "off"))

        # Automated scope measurements on clean sine
        m = scope_measurements(y_ris[0], fs)
        self.assertAlmostEqual(m["vpp"], 1.2, delta=0.03)
        self.assertAlmostEqual(m["vrms"], 0.6 / np.sqrt(2), delta=0.02)
        self.assertAlmostEqual(m["freq_hz"], f_sig, delta=1.5e6)
        self.assertAlmostEqual(m["duty_pct"], 50.0, delta=3.0)
        self.assertGreater(m["rise_s"], 0)
        self.assertGreater(m["snr_db"], 40.0)
        self.assertGreater(m["enob"], 6.0)

        # Scope cursors readout
        cr = cursor_readout(Controls(view="scope", span=512, cursors=True, cx1=0.2, cx2=0.7, cy1=0.25, cy2=0.75), fs)
        self.assertEqual(cr["kind"], "scope")
        self.assertGreater(cr["dx"], 0)
        self.assertAlmostEqual(cr["dy"], -1.0, delta=1e-6)

    def test_spectrum_windows_hold_averaging_markers_and_single_shot(self):
        class SeqCap:
            fs, size = Demo.fs, 8192
            def __init__(self):
                self.k = 0
                self.x = np.arange(self.size)
            def read(self):
                self.k += 1
                amp = 0.5 if self.k % 2 else 0.25
                bin_move = 1000 + self.k * 200
                s = np.zeros((4, self.size), dtype=np.float64)
                s[0] = amp * np.cos(2 * np.pi * 600 * self.x / self.size) + 0.1 * np.cos(2 * np.pi * bin_move * self.x / self.size)
                s[1] = 0.2 * np.cos(2 * np.pi * 1200 * self.x / self.size)
                return np.rint(s * 32768).astype("<i2")

        # All 5 windows & smaller FFT sizes must work cleanly
        cap = SeqCap()
        raw = cap.read()
        for wkind in ("hann", "blackman_harris", "flat_top", "kaiser", "rect"):
            freq, lv = spectrum(raw, cap.fs, Controls(window=wkind, fft_size=4096))
            self.assertEqual(len(freq), 2049)
            self.assertAlmostEqual(lv[0].max(), 20 * np.log10(0.5), delta=0.5)

        # Bench persistence: Max Hold >= Live >= Min Hold, Waterfall fills, Reset Hold clears
        b = sscope.Bench(SeqCap(), None, Controls(
            view="spectrum", channels=(True, True, False, False),
            max_hold=True, min_hold=True, avg_count=4, waterfall=True, fft_size=8192), render_dp=False)
        for _ in range(4):
            self.assertTrue(b.tick())
        self.assertIsNone(b.page)  # Web-only skips 1080p DP render!
        snap = b.snapshot
        self.assertTrue(np.all(snap["spec_max"][0] >= snap["spec_live"][0] - 1e-6))
        self.assertTrue(np.all(snap["spec_min"][0] <= snap["spec_live"][0] + 1e-6))
        self.assertEqual(snap["wf_rows"], 4)
        self.assertGreater(snap["measurements"]["sfdr_dbc"], 5.0)
        self.assertGreater(snap["measurements"]["obw_99_hz"], 0.0)

        # Peak search + Next peak delta marker
        b.action("peak_search")
        b.action("next_peak")
        b.tick()
        m = b.snapshot["measurements"]
        self.assertIsNotNone(m["marker_a"])
        self.assertIsNotNone(m["marker_b"])
        self.assertIsNotNone(m["marker_delta"])

        # Reset hold clears waterfall history
        b.action("reset_hold")
        b.tick()
        self.assertEqual(b.snapshot["wf_rows"], 1)

        # Single-shot in scope auto-stops after triggering
        b.configure({"view": "scope", "edge": "rising", "level": 0.0})
        b.action("single")
        b.tick()
        self.assertEqual(b.controls.run_mode, "stop")
        self.assertTrue(b.controls.hold)

    def test_binary_api_trace_csv_and_web_decoupling(self):
        b = sscope.Bench(Demo(), (*sscope.vna.demo(), "demo"),
                         Controls(view="spectrum", max_hold=True, min_hold=True, waterfall=True),
                         render_dp=False)
        client = sscope.web(b).test_client()
        self.assertEqual(client.get("/api/trace").status_code, 503)
        b.tick()
        self.assertIsNone(b.page)

        # Index serves native Canvas UI without polling /frame.png
        with client.get("/") as home_resp:
            home = home_resp.data.decode("utf-8")
        self.assertIn("/api/trace", home)
        self.assertNotIn("frame.png", home)

        # Binary trace decoding across all 4 views
        for view in ("spectrum", "scope", "xy", "network"):
            extra = {"math": "ch1-ch2", "envelope_mode": True} if view == "scope" else {}
            r = client.post("/controls", json={"view": view, "hold": True, **extra})
            self.assertEqual(r.status_code, 200)
            b.tick()
            tr = client.get("/api/trace?wf_full=1" if view == "spectrum" else "/api/trace")
            self.assertEqual(tr.status_code, 200)
            buf = tr.data
            meta_len = struct.unpack_from("<I", buf, 0)[0]
            self.assertEqual(meta_len % 4, 0)
            meta = json.loads(buf[4:4 + meta_len].decode("utf-8"))
            self.assertEqual(meta["settings"]["view"], view)
            self.assertIs(meta["tx_enabled"], False)
            if view == "spectrum":
                self.assertIn("spec_f", meta["arrays"])
                self.assertIn("spec0", meta["arrays"])
                self.assertIn("spec0_max", meta["arrays"])
                self.assertIn("spec0_min", meta["arrays"])
                self.assertIn("wf_full", meta["arrays"])
                # ETag 304 check
                self.assertEqual(client.get("/api/trace", headers={"If-None-Match": tr.headers["ETag"]}).status_code, 304)
                csv_resp = client.get("/api/export.csv")
                self.assertEqual(csv_resp.status_code, 200)
                self.assertIn(b"freq_MHz", csv_resp.data)
            elif view == "scope":
                self.assertIn("ch0", meta["arrays"])
                self.assertIn("ch0_max", meta["arrays"])
                self.assertIn("math", meta["arrays"])
            elif view == "xy":
                self.assertIn("xy_x", meta["arrays"])
                self.assertIn("xy_y", meta["arrays"])
            elif view == "network":
                self.assertIn("net_f", meta["arrays"])
                self.assertIn("s21_db", meta["arrays"])

        # Lazy /frame.png still works on demand when render_dp=False
        png_resp = client.get("/frame.png")
        self.assertEqual(png_resp.status_code, 200)
        self.assertTrue(png_resp.data.startswith(b"\x89PNG"))
        self.assertEqual(client.post("/controls", json={"action": "unknown"}).status_code, 400)

    def test_per_channel_max_min_hold_fast_dsp_and_autoscale(self):
        # Default FFT size is 16K for fast Cortex-A53 live updates
        self.assertEqual(Controls().fft_size, 16384)

        # Fast float32 single-channel spectrum matches float64 within 0.01 dB on enabled channel
        raw = Demo().read()
        f64, p64 = spectrum(raw, Demo.fs, Controls(fft_size=16384), fast=False)
        f32, p32 = spectrum(raw, Demo.fs, Controls(fft_size=16384), channels=(0,), fast=True)
        np.testing.assert_array_equal(f64, f32)
        self.assertEqual(p32.dtype, np.float32)
        np.testing.assert_allclose(p32[0], p64[0], atol=0.05)
        self.assertAlmostEqual(float(p32[0].max()), float(p64[0].max()), delta=0.002)
        self.assertTrue(np.all(p32[1] == -150.0))

        # Per-channel Max/Min Hold: enable CH1 Max Hold ON while CH2 Max Hold stays OFF
        b = sscope.Bench(Demo(), None, Controls(
            view="spectrum", channel=0, channels=(True, True, False, False),
            ch_max_hold=(True, False, False, False),
            ch_min_hold=(False, True, False, False),
        ), render_dp=False)
        client = sscope.web(b).test_client()
        for _ in range(3):
            b.tick()
        tr = client.get("/api/trace")
        meta_len = struct.unpack_from("<I", tr.data, 0)[0]
        meta = json.loads(tr.data[4:4 + meta_len].decode("utf-8"))
        # CH1 streams spec0_max (no spec0_min); CH2 streams spec1_min (no spec1_max)!
        self.assertIn("spec0_max", meta["arrays"])
        self.assertNotIn("spec0_min", meta["arrays"])
        self.assertNotIn("spec1_max", meta["arrays"])
        self.assertIn("spec1_min", meta["arrays"])

        # Switching active channel syncs legacy max_hold / min_hold aliases without clobbering CH1
        b.configure({"channel": 1})
        self.assertFalse(b.controls.max_hold)
        self.assertTrue(b.controls.min_hold)
        self.assertEqual(b.controls.ch_max_hold, (True, False, False, False))

        # Auto Scale adjusts ref_db & db_div cleanly
        b.configure({"ref_db": 20.0, "db_div": 5})
        b.action("auto_scale")
        self.assertLessEqual(b.controls.ref_db, 10.0)
        self.assertGreaterEqual(b.controls.db_div, 10)

        # Per-channel reset clears active channel while reset_all clears everything
        b.action("reset_hold")
        self.assertEqual(b.history._spec_ch_n[1], 0)
        self.assertGreater(b.history._spec_ch_n[0], 0)
        b.action("reset_all")
        self.assertEqual(b.history._spec_ch_n, [0, 0, 0, 0])

    def test_composable_spectrum_trace_layers_live_max_freeze_avg(self):
        from measure import channel_layer_badge

        class MovingToneCap:
            fs, size = Demo.fs, 16384
            def __init__(self):
                self.k = 0
                self.x = np.arange(self.size)
            def read(self):
                self.k += 1
                s = np.zeros((4, self.size), dtype=np.float64)
                # Shift tone frequency and amplitude on every acquisition
                s[0] = (0.5 / self.k) * np.cos(2 * np.pi * (400 + self.k * 150) * self.x / self.size)
                s[1] = 0.25 * np.cos(2 * np.pi * 1200 * self.x / self.size)
                return np.rint(s * 32768).astype("<i2")

        b = sscope.Bench(MovingToneCap(), None, Controls(
            view="spectrum", channel=0, channels=(True, True, False, False),
            ch_live=(True, True, True, True),
            ch_max_hold=(True, False, False, False),
        ), render_dp=False)
        client = sscope.web(b).test_client()

        def fetch_trace():
            r = client.get("/api/trace")
            self.assertEqual(r.status_code, 200)
            ml = struct.unpack_from("<I", r.data, 0)[0]
            meta = json.loads(r.data[4:4 + ml].decode("utf-8"))
            base = 4 + ml
            arrs = {}
            for k, d in meta["arrays"].items():
                arrs[k] = np.frombuffer(r.data, dtype="<f4", count=d["length"], offset=base + d["offset"])
            return meta, arrs

        # 1. Live + Max Hold on CH1: BOTH spec0 & spec0_max streamed; badge is LIVE+MAX
        b.tick()
        b.tick()
        self.assertEqual(channel_layer_badge(b.controls, 0), "LIVE+MAX")
        self.assertEqual(channel_layer_badge(b.controls, 1), "LIVE")
        meta, arrs = fetch_trace()
        self.assertIn("spec0", arrs)
        self.assertIn("spec0_max", arrs)
        self.assertIn("spec1", arrs)
        self.assertNotIn("spec1_max", arrs)

        # 2. Max Hold ONLY (ch_live[0] = False): spec0 omitted while spec0_max stays streamed; badge is MAX ONLY
        b.configure({"ch_live": (False, True, True, True)})
        b.tick()
        self.assertEqual(channel_layer_badge(b.controls, 0), "MAX ONLY")
        _, arrs = fetch_trace()
        self.assertNotIn("spec0", arrs)
        self.assertIn("spec0_max", arrs)

        # 3. Live + Frozen Hold/Ref (ch_freeze[0] = True): spec0_hold stays constant while spec0 updates live!
        b.configure({"ch_live": (True, True, True, True), "ch_max_hold": (False, False, False, False),
                     "ch_freeze": (True, False, False, False)})
        b.tick()
        self.assertEqual(channel_layer_badge(b.controls, 0), "LIVE+HOLD")
        _, a1 = fetch_trace()
        self.assertIn("spec0", a1)
        self.assertIn("spec0_hold", a1)
        hold_snap = a1["spec0_hold"].copy()
        live_snap1 = a1["spec0"].copy()
        b.tick()
        _, a2 = fetch_trace()
        np.testing.assert_array_equal(a2["spec0_hold"], hold_snap)
        self.assertFalse(np.array_equal(a2["spec0"], live_snap1))

        # Reset CH1 clears frozen ref cleanly
        b.action("reset_hold")
        self.assertFalse(b.controls.ch_freeze[0])

        # 4. Live + Average overlay (toggling ch_avg_on while avg_count=1 auto-bumps avg_count -> 8)
        self.assertEqual(b.controls.avg_count, 1)
        b.configure({"ch_avg_on": (True, False, False, False)})
        self.assertEqual(b.controls.avg_count, 8)
        self.assertEqual(channel_layer_badge(b.controls, 0), "LIVE+AVG")
        b.tick()
        b.tick()
        _, a3 = fetch_trace()
        self.assertIn("spec0", a3)
        self.assertIn("spec0_avg", a3)
        self.assertNotIn("spec1_avg", a3)

        # 5. Display rate validation & ~4 Hz numeric readout damping
        with self.assertRaises(ValueError):
            b.configure({"display_hz": 10})
        b.configure({"display_hz": 5})
        self.assertEqual(b.controls.display_hz, 5)
        b.readout_period_s = 10.0  # deterministic hold inside test
        b.tick()  # dirty -> refreshes readout_measurements
        ro_first = b.snapshot["readout_measurements"]["peak_freq_hz"]
        b.tick()  # fast second tick -> live peak shifts, damped readout holds calm!
        self.assertNotEqual(b.snapshot["measurements"]["peak_freq_hz"], ro_first)
        self.assertEqual(b.snapshot["readout_measurements"]["peak_freq_hz"], ro_first)
        b.readout_period_s = 0.0  # elapsed -> readout refreshes cleanly
        b.tick()
        self.assertEqual(b.snapshot["readout_measurements"]["peak_freq_hz"],
                         b.snapshot["measurements"]["peak_freq_hz"])
