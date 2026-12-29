# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
"""Offline DisplayPort 3-tier HUD, cached chrome, 60 Hz compositor, TTF atlas, and evdev tests."""

import unittest

import numpy as np

from evdev_input import (
    BTN_LEFT, BTN_RIGHT, EV_KEY, EV_REL, EV_SYN, EVENT_STRUCT,
    KEY_LEFTSHIFT, REL_WHEEL, REL_X, REL_Y, EvdevReader, InputEvent,
)
from measure import Controls, Demo
import panel
import sscope
from ui_font import blit_waterfall, draw_text, measure_text, resolve_font_path, rgb565_from_rgb888
import vna


def _ev(ev_type, code, value):
    return EVENT_STRUCT.pack(0, 0, ev_type, code, value)


class _TrackFlushPage(np.ndarray):
    """Mock PynqBuffer (np.ndarray subclass) recording row-slice flush calls."""

    def __new__(cls, shape=(1080, 1920), flushed=None):
        obj = np.zeros(shape, dtype=np.uint16).view(cls)
        obj.flushed = [] if flushed is None else flushed
        obj._row_base = 0
        return obj

    def __array_finalize__(self, obj):
        if obj is None:
            return
        self.flushed = getattr(obj, "flushed", [])
        self._row_base = getattr(obj, "_row_base", 0)

    def flush(self):
        self.flushed.append((self._row_base, self._row_base + self.shape[0]))

    def __getitem__(self, key):
        res = super().__getitem__(key)
        if isinstance(res, _TrackFlushPage) and isinstance(key, slice):
            y0, _, _ = key.indices(self.shape[0])
            res._row_base = self._row_base + y0
            res.flushed = self.flushed
        return res


class DisplayPortUITests(unittest.TestCase):
    def test_ttf_font_atlas_and_rgb565_blending(self):
        self.assertIsNotNone(resolve_font_path("sans"))
        self.assertIsNotNone(resolve_font_path("mono"))
        w, h = measure_text("749.925 MHz Δ-20.6 dB", style="mono", size=14)
        self.assertGreater(w, 60)
        self.assertGreaterEqual(h, 12)

        bg = rgb565_from_rgb888(0x090D14)
        frame = np.full((64, 240), bg, dtype=np.uint16)
        draw_text(frame, 120, 20, "sScope Δμ±Ω", 0xFFD43B, style="sans_bold", size=16, align="center")
        self.assertGreater(int(np.count_nonzero(frame != bg)), 50)
        draw_text(frame, -10, -5, "CLIP", 0xFFFFFF, style="mono", size=12)
        draw_text(frame, 235, 58, "EDGE", 0xFFFFFF, style="mono", size=12)

        wf = np.linspace(-120.0, 0.0, 96 * 512, dtype=np.float32).reshape(96, 512)
        canvas_buf = np.zeros((120, 300), dtype=np.uint16)
        blit_waterfall(canvas_buf, wf, 48, 10, 10, 200, 80, -120.0, 0.0)
        self.assertGreater(len(np.unique(canvas_buf[10:50, 10:210])), 16)

    def test_evdev_decoder_mouse_keyboard_acceleration_and_idle_safety(self):
        with EvdevReader(device_glob="/nonexistent/sscope_evdev_*", pointer_scale=1.0) as reader:
            self.assertEqual(reader.poll(), [])
            payload = b"".join([
                _ev(EV_REL, REL_X, 25),
                _ev(EV_REL, REL_Y, -10),
                _ev(EV_SYN, 0, 0),
                _ev(EV_KEY, KEY_LEFTSHIFT, 1),
                _ev(EV_KEY, BTN_LEFT, 1),
                _ev(EV_KEY, BTN_LEFT, 0),
                _ev(EV_KEY, KEY_LEFTSHIFT, 0),
                _ev(EV_REL, REL_WHEEL, 1),
                _ev(EV_KEY, BTN_RIGHT, 1),
                _ev(EV_KEY, 57, 1),  # KEY_SPACE
                _ev(EV_KEY, 50, 1),  # KEY_M
                _ev(EV_KEY, 3, 1),   # KEY_2
                _ev(EV_KEY, 15, 1),  # KEY_TAB
                _ev(EV_KEY, 35, 1),  # KEY_H
            ])
            events = reader.feed_bytes(payload)
            self.assertEqual(reader.x, 960 + 25)
            self.assertEqual(reader.y, 540 - 10)
            self.assertTrue(reader.seen_pointer)
            kinds = [e.kind for e in events]
            self.assertEqual(kinds, ["move", "down", "up", "wheel", "down", "key", "key", "key", "key", "key"])
            self.assertTrue(events[1].shift and events[1].button == 1)
            self.assertEqual(events[3].delta, 1)
            self.assertEqual(events[4].button, 2)
            self.assertEqual([e.key for e in events[5:]], ["space", "m", "2", "tab", "h"])

            # Clamping at screen borders
            reader.feed_bytes(_ev(EV_REL, REL_X, -9999) + _ev(EV_REL, REL_Y, 9999) + _ev(EV_SYN, 0, 0))
            self.assertEqual((reader.x, reader.y), (0, 1079))

        # Accelerated pointer: 1px nudge stays exact 1px; fast flick accelerates cleanly
        with EvdevReader(device_glob="/nonexistent/sscope_evdev_*", pointer_scale=1.35) as acc:
            acc.feed_bytes(_ev(EV_REL, REL_X, 1) + _ev(EV_SYN, 0, 0))
            self.assertEqual(acc.x, 961)
            acc.feed_bytes(_ev(EV_REL, REL_X, 12) + _ev(EV_SYN, 0, 0))
            self.assertGreater(acc.x - 961, 14)

    def test_three_tier_layout_hierarchy_non_overlapping_and_controls(self):
        b = sscope.Bench(Demo(), (*vna.demo(), "demo"), Controls(view="spectrum"), render_dp=False)
        b.tick()
        ctrl = panel.InputController()

        # Verify ALL views, ALL contextual tabs, AND menu collapsed have zero overlap & clean 3-tier hierarchy
        for view in ("spectrum", "scope", "xy", "network"):
            b.configure({"view": view})
            for menu_open in (True, False):
                tabs = [t[0] for t in panel.MODE_TABS[view]] if menu_open else [None]
                for tab in tabs:
                    keys = panel.softkeys(b.controls, b.views, b.passband, tab=tab,
                                          menu_open=menu_open, fs=Demo.fs)
                    # Top-level mode switcher MUST live in Tier 1 Top Bar (y < TOP_H), NEVER in right inspector!
                    mode_keys = [k for k in keys if k.id.startswith("view:")]
                    self.assertTrue(mode_keys)
                    for mk in mode_keys:
                        self.assertLess(mk.y + mk.h, panel.TOP_H)
                        self.assertLess(mk.x + mk.w, panel.RAIL_X)
                    # Channel cards live in Tier 2 Bottom Dock (y >= DOCK_Y)
                    ch_keys = [k for k in keys if k.id.startswith("ch:") and k.id[3:].isdigit()]
                    self.assertEqual(len(ch_keys), 4)
                    for ck in ch_keys:
                        self.assertGreaterEqual(ck.y, panel.DOCK_Y)
                    # Zero overlap across the entire 1920x1080 screen
                    for i, a in enumerate(keys):
                        self.assertGreaterEqual(a.x, 0)
                        self.assertGreaterEqual(a.y, 0)
                        self.assertLessEqual(a.x + a.w, panel.SCREEN_W)
                        self.assertLessEqual(a.y + a.h, panel.SCREEN_H)
                        for other in keys[i + 1:]:
                            overlap = (a.x < other.x + other.w and a.x + a.w > other.x
                                       and a.y < other.y + other.h and a.y + a.h > other.y)
                            self.assertFalse(overlap, f"{view}/{tab}/menu={menu_open}: {a.id} overlaps {other.id}")

        # Interactive workflow: switch tabs, toggle per-channel Max Hold, markers, wheel, menu collapse
        b.configure({"view": "spectrum"})
        b.tick()

        def click_key(key_id):
            keys = panel.softkeys(b.controls, b.views, b.passband,
                                  tab=ctrl.active_tab(b.controls.view), menu_open=ctrl.menu_open, fs=Demo.fs)
            k = next(x for x in keys if x.id == key_id)
            cx, cy = k.x + k.w // 2, k.y + k.h // 2
            self.assertIsNotNone(ctrl.handle_event(b, InputEvent("down", cx, cy, button=1)))

        click_key("tab:trace")
        self.assertEqual(ctrl.active_tab("spectrum"), "trace")
        click_key("spec:max_hold")
        click_key("spec:freeze")
        click_key("spec:avg_on")
        click_key("spec:waterfall")
        click_key("ui:rate_dn")
        self.assertEqual(b.controls.display_hz, 15)
        click_key("ui:rate_rst")
        self.assertEqual(b.controls.display_hz, 30)
        # Enable & select CH2 via Tier 2 bottom dock -> CH1 layers stay independent of CH2!
        click_key("ch:1")
        self.assertEqual(b.controls.channels[:2], (True, True))
        self.assertEqual(b.controls.channel, 1)
        self.assertEqual(b.controls.ch_max_hold, (True, False, False, False))
        self.assertEqual(b.controls.ch_freeze, (True, False, False, False))
        self.assertEqual(b.controls.ch_avg_on, (True, False, False, False))
        self.assertEqual(b.controls.avg_count, 8)
        self.assertFalse(b.controls.max_hold)
        self.assertTrue(b.controls.waterfall)

        # Collapse & expand inspector via Tier 1 MENU toggle
        click_key("ui:menu")
        self.assertFalse(ctrl.menu_open)
        click_key("ui:menu")
        self.assertTrue(ctrl.menu_open)

        # Click inside spectrum plot -> Marker A; Shift+click -> Marker B; Wheel zooms
        self.assertEqual(ctrl.handle_event(b, InputEvent("down", panel.PLOT_X + 300, panel.PLOT_Y + 120, button=1)), "ctrl")
        self.assertIsNotNone(b.controls.marker_a)
        self.assertEqual(ctrl.handle_event(b, InputEvent("down", panel.PLOT_X + 600, panel.PLOT_Y + 120, button=1, shift=True)), "ctrl")
        self.assertIsNotNone(b.controls.marker_b)
        self.assertEqual(ctrl.handle_event(b, InputEvent("wheel", panel.PLOT_X + 400, panel.PLOT_Y + 200, delta=1)), "ctrl")
        self.assertLess(b.controls.right - b.controls.left, 1.0)

        # Keyboard shortcuts + Scope trigger drag
        ctrl.handle_event(b, InputEvent("key", 0, 0, key="space"))
        self.assertTrue(b.controls.hold)
        ctrl.handle_event(b, InputEvent("key", 0, 0, key="v"))
        self.assertEqual(b.controls.view, "scope")
        pw = panel.plot_width(ctrl.menu_open)
        ctrl.handle_event(b, InputEvent("down", panel.PLOT_X + pw + 8, panel.PLOT_Y + 150, button=1))
        self.assertGreater(b.controls.level, 0.2)
        ctrl.handle_event(b, InputEvent("up", panel.PLOT_X + pw + 8, panel.PLOT_Y + 150, button=1))

    def test_scene_renderer_chrome_hover_caching_and_3slot_compositor(self):
        b = sscope.Bench(Demo(), (*vna.demo(), "demo"), Controls(view="spectrum"), render_dp=False)
        b.tick()
        renderer = panel.SceneRenderer()
        comp = sscope.DisplayCompositor(n_slots=3)
        pages = [_TrackFlushPage() for _ in range(3)]

        # 1. First render builds chrome once; steady-state frames must NEVER rebuild chrome!
        buf, cg, ug, dg, layout = renderer.render(b.snapshot, views=b.views, hover_id=None)
        self.assertEqual(renderer.chrome_rebuilds, 1)
        self.assertEqual(renderer.dynamic_renders, 1)

        # Prime all 3 DRM buffer slots with initial full frame
        for s in range(3):
            mode = comp.compose(pages[s], s, buf, cg, ug, dg, layout, pointer=(960, 540))
            self.assertEqual(mode, "full")

        # 2. Mouse-only move across all 3 slots -> cursor-only fast path & partial-row flush ONLY!
        for step in range(3):
            pages[step].flushed.clear()
            mode = comp.compose(pages[step], step, buf, cg, ug, dg, layout, pointer=(500 + step * 10, 400))
            self.assertEqual(mode, "cursor")
            total_rows = sum(y1 - y0 for y0, y1 in pages[step].flushed)
            self.assertLess(total_rows, 80, f"cursor-only flip flushed too many rows: {total_rows}")
            # Verify old cursor at (960, 540) was cleanly restored to match cursor-free scene_buf!
            np.testing.assert_array_equal(
                np.asarray(pages[step])[540:562, 960:976], buf[540:562, 960:976])

        # 3. Hover-only change -> zero chrome rebuilds AND zero plot dynamic re-renders!
        buf2, cg2, ug2, dg2, layout2 = renderer.render(b.snapshot, views=b.views, hover_id="acq:runstop")
        self.assertEqual(renderer.chrome_rebuilds, 1)
        self.assertEqual(renderer.dynamic_renders, 1)
        self.assertEqual(renderer.hover_only_renders, 1)
        self.assertEqual(cg2, cg)
        self.assertEqual(dg2, dg)
        self.assertGreater(ug2, ug)

        # 4. Next trace snapshot -> dynamic update only (still 0 chrome rebuilds!)
        b.tick()
        buf3, cg3, ug3, dg3, layout3 = renderer.render(b.snapshot, views=b.views, hover_id="acq:runstop")
        self.assertEqual(renderer.chrome_rebuilds, 1)
        self.assertEqual(renderer.dynamic_renders, 2)
        self.assertGreater(dg3, dg2)
        pages[0].flushed.clear()
        mode = comp.compose(pages[0], 0, buf3, cg3, ug3, dg3, layout3, pointer=(520, 400))
        self.assertEqual(mode, "partial")

    def test_peak_label_collision_avoidance(self):
        # Two nearly adjacent peaks must never have overlapping callout bounding boxes
        peaks = [
            {"freq_hz": 749.9e6, "db": -28.0, "bin": 2500},
            {"freq_hz": 755.0e6, "db": -29.0, "bin": 2517},
            {"freq_hz": 760.0e6, "db": -31.0, "bin": 2534},
            {"freq_hz": 765.0e6, "db": -32.0, "bin": 2551},
        ]
        placed = panel.place_peak_labels(peaks, 0.0, 2457.6e6, 0.0, -120.0, 76, 66, 1538, 836)
        self.assertEqual(len(placed), 4)
        for i, (_, _, lx, ly, bw, bh, _) in enumerate(placed):
            for _, _, ox, oy, ow, oh, _ in placed[i + 1:]:
                overlap = lx < ox + ow and lx + bw > ox and ly < oy + oh and ly + bh > oy
                self.assertFalse(overlap, f"peak labels collided: {(lx, ly, bw, bh)} vs {(ox, oy, ow, oh)}")


if __name__ == "__main__":
    unittest.main()
