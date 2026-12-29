# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
"""Benchtop 1920x1080 DisplayPort 3-tier HUD with cached chrome & native Rust blitters."""

from dataclasses import dataclass
import math

import numpy as np

from measure import (
    GRID_HDIVS, GRID_VDIVS, VALID_AVGS, VALID_DB_DIVS, VALID_DISPLAY_HZ, VALID_EDGES,
    VALID_FFT_SIZES, VALID_GAINS, VALID_MATH, VALID_NZ, VALID_SPANS,
    VALID_TRIG_MODES, VALID_WINDOWS, channel_layer_badge, effective_band, envelope,
)
from canvas_sw import Canvas, blit_rect, draw_cursor, fill_band, fill_rect, rgb565
from ui_font import blit_waterfall, draw_text, measure_text, waterfall_lut_rgb565

# Benchtop dark slate palette (Tektronix MSO / Keysight Infiniium / R&S FSV inspired)
BG = 0x090D14
BAR = 0x0C121B
BAR_WELL = 0x070B11
RAIL_BG = 0x0E1520
CARD = 0x111A27
CARD_SEL = 0x162438
BTN = 0x172233
BTN_ON = 0x1B385B
BTN_HOVER = 0x22344D
BORDER = 0x1E2B3D
BORDER_HI = 0x2F4460
ACCENT = 0x38BDF8
PLOT_BG = 0x05090F
GRID = 0x162231
GRID_MAJ = 0x23354C
GRID_TICK = 0x2D4563
TEXT = 0xE8F0F8
MUTED = 0x7F97B0
DIM = 0x526982
WARN = 0xFBBF24
RUN_CLR = 0x22C55E
STOP_CLR = 0xEF4444

# Classic benchtop per-channel color families (strictly one distinct hue per channel!)
# Live: saturated primary | Dim Live (under Avg) | Max: light pastel dashed | Min: deep dotted
# Hold/Ref: cool muted dash-dot | Avg: bright crisp thick solid
CH_COLORS = (0xFFD43B, 0x22D3EE, 0xF472B6, 0x4ADE80)
CH_LIVE_DIM = (0xB59528, 0x1795AA, 0xB34B82, 0x319C58)
CH_MAX_COLORS = (0xFFF0A8, 0xA5F3FC, 0xFBCFE8, 0xBBF7D0)
CH_MIN_COLORS = (0x8A7020, 0x11697A, 0x7D2D58, 0x1E6B3A)
CH_HOLD_COLORS = (0xD9C57B, 0x7CC8D9, 0xD494B8, 0x84C99E)
CH_AVG_COLORS = (0xFFE87C, 0x67E8F9, 0xF9A8D4, 0x86EFAC)
CH_NAMES = ("CH1", "CH2", "CH3", "CH4")
ADC_NAMES = ("ADC A", "ADC B", "ADC C", "ADC D")
MATH_CLR = 0xF1F5F9
CURSOR_CLR = 0xCBD5E1
MKR_A_CLR = 0xFDE047
MKR_B_CLR = 0x38BDF8

# 1920x1080 3-tier layout constants (single source of truth for rendering & hit-testing)
SCREEN_W, SCREEN_H = 1920, 1080
TOP_H = 46
TOP_DYN_RECT = (462, 0, 996, TOP_H)
RAIL_X, RAIL_W = 1640, 280
PLOT_X, PLOT_Y, PLOT_W, PLOT_H = 76, 66, 1538, 836
PLOT_W_FULL = 1816
SPEC_WF_H = 544
WF_Y, WF_H = 634, 268
DOCK_Y, DOCK_H = 950, 130
CARD_Y, CARD_H = 960, 110
MEAS_X, MEAS_Y, MEAS_W, MEAS_H = 628, 960, 1000, 110
MEAS_W_FULL = 1280

# Per-mode contextual inspector tabs (NEVER mixes top-level instrument mode here)
MODE_TABS = {
    "spectrum": (("freq", "FREQ"), ("trace", "TRACE"), ("ampl", "AMPL"), ("marker", "MARKER")),
    "scope": (("vert", "VERT"), ("horiz", "HORIZ"), ("trig", "TRIG"), ("meas", "MEAS")),
    "xy": (("xy", "XY"), ("vert", "VERT"), ("horiz", "HORIZ")),
    "network": (("vna", "VNA"),),
}
HOLDOFF_STEPS = (0, 64, 256, 1024, 4096, 16384)


def plot_width(menu_open=True):
    return PLOT_W if menu_open else PLOT_W_FULL


def meas_width(menu_open=True):
    return MEAS_W if menu_open else MEAS_W_FULL


def resolve_tab(view, tab=None):
    tabs = MODE_TABS.get(view, MODE_TABS["spectrum"])
    valid = [t[0] for t in tabs]
    return tab if tab in valid else valid[0]


def fmt_freq(hz):
    if hz is None or not math.isfinite(hz):
        return "--"
    a = abs(hz)
    if a >= 1e9:
        return f"{hz / 1e9:.4f} GHz"
    if a >= 1e6:
        return f"{hz / 1e6:.3f} MHz"
    if a >= 1e3:
        return f"{hz / 1e3:.2f} kHz"
    return f"{hz:.1f} Hz"


def fmt_time(sec):
    if sec is None or not math.isfinite(sec):
        return "--"
    a = abs(sec)
    if a >= 1e-3:
        return f"{sec * 1e3:.3f} ms"
    if a >= 1e-6:
        return f"{sec * 1e6:.3f} μs"
    if a >= 1e-9:
        return f"{sec * 1e9:.2f} ns"
    return f"{sec * 1e12:.1f} ps"


def _cycle(seq, cur, step=1):
    idx = seq.index(cur) if cur in seq else 0
    return seq[(idx + step) % len(seq)]


def _clamp_step(seq, cur, step):
    idx = seq.index(cur) if cur in seq else 0
    return seq[max(0, min(len(seq) - 1, idx + step))]


@dataclass(frozen=True)
class Softkey:
    id: str
    x: int
    y: int
    w: int
    h: int
    label: str
    value: str = ""
    active: bool = False
    accent: int = ACCENT
    kind: str = "btn"  # mode | acq | menu | card | tab | toggle | step_btn | step_val | seg | action
    sub: str = ""
    selected: bool = False
    disabled: bool = False

    def contains(self, px, py):
        return self.x <= px < self.x + self.w and self.y <= py < self.y + self.h

    @property
    def rect(self):
        return (self.x, self.y, self.w, self.h)


def _inspector_sections(config, tab, fs=None, passband=None):
    """Return (sections, controls) for the right-hand contextual tabbed inspector."""
    sections = []  # (y, title)
    keys = []
    rx = RAIL_X + 12
    rw = RAIL_W - 24  # 256 px
    y = 104

    def section(title):
        nonlocal y
        sections.append((y, title))
        y += 20

    def toggle(sid, lbl, on, accent=ACCENT, on_txt="ON", off_txt="OFF", h=40):
        nonlocal y
        keys.append(Softkey(sid, rx, y, rw, h, lbl, on_txt if on else off_txt,
                            active=on, accent=accent, kind="toggle"))
        y += h + 6

    def stepper(id_dn, id_mid, id_up, lbl, val, accent=ACCENT, mid_active=False):
        nonlocal y
        sections.append((y, lbl))
        y += 17
        bw = 44
        mw = rw - 2 * bw - 8
        keys.append(Softkey(id_dn, rx, y, bw, 36, "−", "", active=False, accent=accent, kind="step_btn"))
        keys.append(Softkey(id_mid, rx + bw + 4, y, mw, 36, val, "", active=mid_active, accent=accent, kind="step_val"))
        keys.append(Softkey(id_up, rx + bw + mw + 8, y, bw, 36, "+", "", active=False, accent=accent, kind="step_btn"))
        y += 46

    def segmented(lbl, items, accent=ACCENT, disabled=False):
        nonlocal y
        sections.append((y, lbl))
        y += 17
        gap = 4
        n = len(items)
        bw = (rw - gap * (n - 1)) // n
        for i, (sid, txt, act, item_acc) in enumerate(items):
            w = bw if i < n - 1 else (rw - i * (bw + gap))
            keys.append(Softkey(sid, rx + i * (bw + gap), y, w, 34, txt, "",
                                active=act, accent=item_acc or accent, kind="seg", disabled=disabled))
        y += 44

    def action_row(specs):
        nonlocal y
        gap = 6
        n = len(specs)
        bw = (rw - gap * (n - 1)) // n
        for i, (sid, lbl, act, acc) in enumerate(specs):
            w = bw if i < n - 1 else (rw - i * (bw + gap))
            keys.append(Softkey(sid, rx + i * (bw + gap), y, w, 38, lbl, "",
                                active=act, accent=acc, kind="action"))
        y += 46

    if config.view == "spectrum":
        if tab == "freq":
            span_txt = f"{(config.right - config.left) * 100:.1f}%"
            if fs:
                (lo, hi), _, _ = effective_band(fs, config, passband)
                span_txt = fmt_freq((hi - lo) * (config.right - config.left))
            section("FREQUENCY SPAN")
            stepper("spec:zoom_out", "spec:fullspan", "spec:zoom_in", "SPAN ZOOM (− OUT / + IN)", span_txt, ACCENT)
            action_row([
                ("spec:pan_l", "◀ PAN", False, ACCENT),
                ("spec:fullspan_btn", "FULL SPAN", False, ACCENT),
                ("spec:pan_r", "PAN ▶", False, ACCENT),
            ])
            y += 6
            section("RESOLUTION & WINDOW")
            rbw_s = f"{config.fft_size // 1024}k"
            if fs:
                rbw_s += f" · {fmt_freq(fs / config.fft_size)}"
            stepper("spec:fft_dn", "spec:fft", "spec:fft_up", "FFT SIZE / BIN Δf", rbw_s, ACCENT)
            win_lbl = {"hann": "Hann", "blackman_harris": "Blackman-Harris", "flat_top": "Flat-Top",
                       "kaiser": "Kaiser β=10", "rect": "Rectangular"}[config.window]
            stepper("spec:win_dn", "spec:win", "spec:win_up", "WINDOW FUNCTION", win_lbl, ACCENT)
            y += 6
            section("NYQUIST ZONE" + (" (FILTERED)" if passband else ""))
            segmented("BAND ALIASING ASSUMPTION", [
                (f"spec:nz:{z}", f"NZ{z}", config.nz == z, WARN) for z in VALID_NZ
            ], WARN, disabled=bool(passband))

        elif tab == "trace":
            ch = config.channel
            ch_clr = CH_COLORS[ch]
            ch_lbl = f"{CH_NAMES[ch]} ({ADC_NAMES[ch]})"
            avg_on = config.ch_avg_on[ch] and config.avg_count > 1
            section(f"TRACE LAYERS · {ch_lbl}")
            toggle("spec:live", f"{CH_NAMES[ch]} Live (Clr/Wr)", config.ch_live[ch], ch_clr, h=36)
            toggle("spec:max_hold", f"{CH_NAMES[ch]} Max Hold", config.ch_max_hold[ch], CH_MAX_COLORS[ch], h=36)
            toggle("spec:min_hold", f"{CH_NAMES[ch]} Min Hold", config.ch_min_hold[ch], ch_clr, h=36)
            toggle("spec:freeze", f"{CH_NAMES[ch]} Hold / Ref", config.ch_freeze[ch], CH_HOLD_COLORS[ch],
                   on_txt="HELD", off_txt="OFF", h=36)
            toggle("spec:avg_on", f"{CH_NAMES[ch]} Average", avg_on, CH_AVG_COLORS[ch], h=36)
            stepper("spec:avg_dn", "spec:avg_rst", "spec:avg_up", "AVERAGE COUNT (N)",
                    "OFF (1x)" if config.avg_count == 1 else f"{config.avg_count}x", ch_clr,
                    mid_active=(config.avg_count > 1))
            action_row([
                ("act:reset_hold", f"Reset {CH_NAMES[ch]}", False, ch_clr),
                ("act:reset_all", "Reset All", False, WARN),
            ])
            y += 4
            section("DISPLAY & SPECTROGRAM")
            toggle("spec:waterfall", "Waterfall Display", config.waterfall, ACCENT, h=36)
            stepper("ui:rate_dn", "ui:rate_rst", "ui:rate_up", "SWEEP DISPLAY RATE",
                    f"{config.display_hz} Hz", ACCENT, mid_active=(config.display_hz != 30))

        elif tab == "ampl":
            section("VERTICAL AMPLITUDE")
            stepper("spec:ref_dn", "spec:ref_zero", "spec:ref_up", "REFERENCE LEVEL",
                    f"{config.ref_db:+.0f} dBFS", ACCENT)
            segmented("SCALE (dB / DIV)", [
                (f"spec:dbdiv:{d}", f"{d} dB", config.db_div == d, ACCENT) for d in VALID_DB_DIVS
            ], ACCENT)
            y += 6
            section("AUTOMATIC SCALING")
            action_row([("act:auto_scale", "Auto Scale Amplitude", False, RUN_CLR)])

        else:  # marker
            section("PEAK MARKERS")
            toggle("spec:peaks", "Auto Peak Callouts (M1–M4)", config.peaks_on, MKR_A_CLR)
            action_row([
                ("act:peak_search", "Peak → Mkr A", config.marker_a is not None, MKR_A_CLR),
                ("act:next_peak", "Next → ΔB", config.marker_b is not None, MKR_B_CLR),
            ])
            action_row([("spec:clr_mkrs", "Clear User Markers", False, MUTED)])
            y += 8
            section("MEASUREMENT CURSORS")
            toggle("ui:cursors", "X / Y Cursors", config.cursors, CURSOR_CLR)

    elif config.view == "scope":
        ch = config.channel
        ch_clr = CH_COLORS[ch]
        ag = config.ch_gains[ch]
        ao = config.ch_offsets[ch]
        if tab == "vert":
            section(f"ACTIVE CHANNEL · {CH_NAMES[ch]}")
            stepper("scope:gain_dn", "scope:gain_rst", "scope:gain_up", "VERTICAL SCALE",
                    f"{0.25 / ag:.3g} FS/div ({ag}x)", ch_clr)
            stepper("scope:off_dn", "scope:off_zero", "scope:off_up", "VERTICAL OFFSET",
                    f"{ao:+.1f} div", ch_clr, mid_active=(abs(ao) > 1e-6))
            action_row([("scope:off_zero_btn", "Zero Offset", False, ch_clr)])
            y += 8
            section("MATH & CHANNELS")
            segmented("MATH CHANNEL", [
                ("scope:math:off", "OFF", config.math == "off", MUTED),
                ("scope:math:ch1-ch2", "1−2", config.math == "ch1-ch2", MATH_CLR),
                ("scope:math:ch1+ch2", "1+2", config.math == "ch1+ch2", MATH_CLR),
                ("scope:math:ch1*ch2", "1×2", config.math == "ch1*ch2", MATH_CLR),
            ], MATH_CLR)
            all_on = all(config.channels)
            action_row([("ch:all", "CH1 Only" if all_on else "Enable All 4 Ch", all_on, ACCENT)])

        elif tab == "horiz":
            section("HORIZONTAL TIMEBASE")
            tb_val = f"{config.span} pts"
            if fs:
                tb_val = f"{fmt_time(config.span / (fs * GRID_HDIVS))}/div"
            stepper("scope:span_dn", "scope:span_mid", "scope:span_up", f"TIME / DIV ({config.span} pts)",
                    tb_val, ACCENT)
            stepper("scope:hpos_l", "scope:hpos_zero", "scope:hpos_r", "TRIGGER POSITION (H-POS)",
                    f"{config.h_pos:+.2f} span", ACCENT, mid_active=(abs(config.h_pos) > 1e-6))
            action_row([("scope:hpos_zero_btn", "Center Trigger (0.00)", False, ACCENT)])
            y += 8
            section("ACQUISITION PROCESSING")
            stepper("scope:avg_dn", "scope:avg_rst", "scope:avg_up", "WAVEFORM AVERAGING",
                    "OFF (1x)" if config.avg_count == 1 else f"{config.avg_count}x", ACCENT,
                    mid_active=(config.avg_count > 1))
            toggle("scope:env", "Min / Max Envelope", config.envelope_mode, CH_COLORS[ch])
            action_row([("act:reset_hold", f"Reset {CH_NAMES[ch]}", False, CH_COLORS[ch]),
                        ("act:reset_all", "Reset All", False, WARN)])
            stepper("ui:rate_dn", "ui:rate_rst", "ui:rate_up", "SWEEP DISPLAY RATE",
                    f"{config.display_hz} Hz", ACCENT, mid_active=(config.display_hz != 30))

        elif tab == "trig":
            section("TRIGGER CONDITION")
            segmented("SOURCE", [
                (f"scope:tsrc:{i}", CH_NAMES[i], config.trig_src == i, CH_COLORS[i]) for i in range(4)
            ], CH_COLORS[config.trig_src])
            segmented("SWEEP MODE", [
                ("scope:tmode:auto", "AUTO", config.trig_mode == "auto", ACCENT),
                ("scope:tmode:normal", "NORM", config.trig_mode == "normal", WARN),
                ("scope:tmode:single", "SINGLE", config.trig_mode == "single", WARN),
            ], WARN)
            segmented("SLOPE / EDGE", [
                ("scope:edge:rising", "RISE", config.edge == "rising", WARN),
                ("scope:edge:falling", "FALL", config.edge == "falling", WARN),
                ("scope:edge:either", "BOTH", config.edge == "either", WARN),
                ("scope:edge:free", "FREE", config.edge == "free", MUTED),
            ], WARN)
            y += 4
            section("THRESHOLD & HOLDOFF")
            stepper("scope:lvl_dn", "scope:lvl_zero", "scope:lvl_up", "TRIGGER LEVEL",
                    f"{config.level:+.3f} FS", WARN)
            stepper("scope:ho_dn", "scope:ho_zero", "scope:ho_up", "TRIGGER HOLDOFF",
                    f"{config.holdoff} pts", ACCENT, mid_active=(config.holdoff > 0))

        else:  # meas
            section("MEASUREMENT CURSORS")
            toggle("ui:cursors", "Time / Amplitude Cursors", config.cursors, CURSOR_CLR)
            y += 6
            section("STATISTICS & PERSISTENCE")
            action_row([("act:reset_hold", "Clear Hold & Envelope", False, WARN)])

    elif config.view == "xy":
        xch, ych = config.xy_pair
        if tab == "xy":
            section("LISSAJOUS SOURCES")
            segmented("X-AXIS CHANNEL", [
                (f"xy:x:{i}", CH_NAMES[i], xch == i, CH_COLORS[i]) for i in range(4)
            ], CH_COLORS[xch])
            segmented("Y-AXIS CHANNEL", [
                (f"xy:y:{i}", CH_NAMES[i], ych == i, CH_COLORS[i]) for i in range(4)
            ], CH_COLORS[ych])
            y += 6
            section("DISPLAY SCALE & TRACE")
            ag = config.ch_gains[config.channel]
            stepper("scope:gain_dn", "scope:gain_rst", "scope:gain_up", "ACTIVE SCALE GAIN",
                    f"{ag}x", CH_COLORS[config.channel])
            stepper("scope:span_dn", "scope:span_mid", "scope:span_up", "RECORD LENGTH",
                    f"{config.span} pts", ACCENT)
            stepper("scope:avg_dn", "scope:avg_rst", "scope:avg_up", "AVERAGING",
                    "OFF (1x)" if config.avg_count == 1 else f"{config.avg_count}x", ACCENT,
                    mid_active=(config.avg_count > 1))
            stepper("ui:rate_dn", "ui:rate_rst", "ui:rate_up", "SWEEP DISPLAY RATE",
                    f"{config.display_hz} Hz", ACCENT, mid_active=(config.display_hz != 30))
            action_row([("act:reset_hold", "Reset Trace", False, WARN)])
        elif tab == "vert":
            return _inspector_sections(
                type("_C", (), {**config.__dict__, "view": "scope"})(), "vert", fs, passband)
        else:
            return _inspector_sections(
                type("_C", (), {**config.__dict__, "view": "scope"})(), "horiz", fs, passband)

    return sections, keys


def softkeys(config, views, passband=None, *, tab=None, menu_open=True, fs=None, clipped_flags=None):
    """Build ALL interactive 3-tier controls (Top Bar + Bottom Channel Dock + Tabbed Inspector)."""
    keys = []
    avail = [v for v in ("spectrum", "scope", "xy", "network") if v in views]
    clip = clipped_flags or (False, False, False, False)

    # --- TIER 1: Top Instrument Application Bar (y = 0..46) ---
    mode_labels = {"spectrum": "SPECTRUM", "scope": "SCOPE", "xy": "XY", "network": "VNA"}
    mode_widths = {"spectrum": 96, "scope": 72, "xy": 46, "network": 58}
    mx = 148
    for v in avail:
        w = mode_widths[v]
        keys.append(Softkey(f"view:{v}", mx, 8, w, 30, mode_labels[v], "",
                            active=(config.view == v), accent=ACCENT, kind="mode"))
        mx += w + 4

    # Right-hand Acquisition Transport Cluster (keysight/tek top-right hardware cluster)
    running = config.run_mode == "run" and not config.hold
    keys.append(Softkey("acq:runstop", 1472, 8, 114, 30,
                        "● RUN" if running else "■ STOP", "",
                        active=running, accent=RUN_CLR if running else STOP_CLR, kind="acq"))
    keys.append(Softkey("acq:single", 1594, 8, 86, 30,
                        "SINGLE", "", active=(config.run_mode == "single"), accent=WARN, kind="acq"))
    keys.append(Softkey("acq:force", 1688, 8, 76, 30,
                        "FORCE", "", active=False, accent=ACCENT, kind="acq"))
    keys.append(Softkey("ui:menu", 1784, 8, 124, 30,
                        "MENU ▸" if menu_open else "◂ MENU", "",
                        active=menu_open, accent=ACCENT, kind="menu"))

    # --- TIER 2: Bottom Channel Badge Dock (x = 12..614, y = 960..1070) ---
    cw, cgap = 114, 8
    for i in range(4):
        on = config.channels[i]
        sel = config.channel == i
        if config.view == "spectrum":
            val = channel_layer_badge(config, i)
            sub = "CLIP!" if clip[i] else (f"NZ{config.nz}" + ("*" if passband else "") if sel else ADC_NAMES[i])
        else:
            g = config.ch_gains[i]
            off = config.ch_offsets[i]
            val = f"{0.25 / g:.2g}/div" if on else "OFF"
            if clip[i]:
                sub = "CLIP!"
            elif config.view == "scope" and config.trig_src == i:
                sub = f"TRIG {off:+.1f}d" if abs(off) > 1e-6 else "TRIG SRC"
            else:
                sub = f"{off:+.1f} div" if (on and abs(off) > 1e-6) else ADC_NAMES[i]
        keys.append(Softkey(f"ch:{i}", 12 + i * (cw + cgap), CARD_Y, cw, CARD_H,
                            CH_NAMES[i], val, active=on, accent=CH_COLORS[i],
                            kind="card", sub=sub, selected=sel))

    # 5th card in dock: MATH (Scope) / TRACE (Spectrum) / XY PAIR (XY)
    mx5 = 12 + 4 * (cw + cgap)
    if config.view == "scope":
        m_on = config.math != "off"
        keys.append(Softkey("scope:math_cycle", mx5, CARD_Y, cw, CARD_H,
                            "MATH", config.math.upper() if m_on else "OFF",
                            active=m_on, accent=MATH_CLR, kind="card",
                            sub="TAP TO CYCLE"))
    elif config.view == "spectrum":
        wf_s = "WF ON" if config.waterfall else "NO WF"
        keys.append(Softkey("spec:waterfall", mx5, CARD_Y, cw, CARD_H,
                            "SPECTRO", "WATERFALL" if config.waterfall else "SINGLE",
                            active=config.waterfall, accent=ACCENT, kind="card",
                            sub=wf_s))
    elif config.view == "xy":
        xch, ych = config.xy_pair
        keys.append(Softkey("xy:swap", mx5, CARD_Y, cw, CARD_H,
                            "XY PAIR", f"{CH_NAMES[xch]}/{CH_NAMES[ych]}",
                            active=True, accent=ACCENT, kind="card", sub="TAP TO SWAP"))
    else:
        keys.append(Softkey("vna:info", mx5, CARD_Y, cw, CARD_H,
                            "2-PORT", "50 Ω", active=True, accent=ACCENT, kind="card", sub="S11..S22"))

    # --- TIER 3: Right-Hand Contextual Tabbed Inspector (collapsible) ---
    if menu_open:
        active_tab = resolve_tab(config.view, tab)
        tabs = MODE_TABS.get(config.view, MODE_TABS["spectrum"])
        tx, tw_total = RAIL_X + 12, RAIL_W - 24
        tgap = 4
        tbw = (tw_total - tgap * (len(tabs) - 1)) // len(tabs)
        for i, (tid, tlbl) in enumerate(tabs):
            w = tbw if i < len(tabs) - 1 else (tw_total - i * (tbw + tgap))
            keys.append(Softkey(f"tab:{tid}", tx + i * (tbw + tgap), 56, w, 34,
                                tlbl, "", active=(tid == active_tab), accent=ACCENT, kind="tab"))
        _, insp_keys = _inspector_sections(config, active_tab, fs=fs, passband=passband)
        keys.extend(insp_keys)

    return keys


class InputController:
    """Translates evdev mouse/keyboard events into unified Bench + inspector mutations."""

    def __init__(self):
        self.dragging_trig = False
        self.hover_id = None
        self.pointer = None
        self.menu_open = True
        self.tabs = {v: MODE_TABS[v][0][0] for v in MODE_TABS}

    def active_tab(self, view):
        return resolve_tab(view, self.tabs.get(view))

    def apply_softkey(self, bench, key_id, *, right_click=False):
        c = bench.controls
        if key_id.startswith("view:"):
            bench.configure({"view": key_id.split(":", 1)[1]})
        elif key_id.startswith("tab:"):
            self.tabs[c.view] = key_id.split(":", 1)[1]
        elif key_id == "ui:menu":
            self.menu_open = not self.menu_open
        elif key_id == "acq:runstop":
            running = c.run_mode == "run" and not c.hold
            bench.configure({"run_mode": "stop" if running else "run"})
        elif key_id == "acq:single":
            bench.action("single")
        elif key_id == "acq:force":
            bench.action("force_trig")
        elif key_id.startswith("ch:") and key_id[3:].isdigit():
            idx = int(key_id[3:])
            if right_click:
                bench.configure({"channel": idx})
            else:
                ch = list(c.channels)
                if ch[idx] and c.channel == idx and sum(ch) > 1:
                    ch[idx] = False
                    nxt = next(i for i, on in enumerate(ch) if on)
                    bench.configure({"channels": tuple(ch), "channel": nxt})
                elif ch[idx] and c.channel != idx:
                    bench.configure({"channel": idx})
                else:
                    ch[idx] = True
                    bench.configure({"channels": tuple(ch), "channel": idx})
        elif key_id == "ch:all":
            if all(c.channels):
                ch = [False, False, False, False]
                ch[c.channel] = True
                bench.configure({"channels": tuple(ch)})
            else:
                bench.configure({"channels": (True, True, True, True)})
        elif key_id == "spec:live":
            lv = list(c.ch_live)
            lv[c.channel] = not lv[c.channel]
            bench.configure({"ch_live": tuple(lv)})
        elif key_id == "spec:max_hold":
            bench.configure({"max_hold": not c.ch_max_hold[c.channel]})
        elif key_id == "spec:min_hold":
            bench.configure({"min_hold": not c.ch_min_hold[c.channel]})
        elif key_id == "spec:freeze":
            fr = list(c.ch_freeze)
            fr[c.channel] = not fr[c.channel]
            bench.configure({"ch_freeze": tuple(fr)})
        elif key_id == "spec:avg_on":
            av = list(c.ch_avg_on)
            currently_on = av[c.channel] and c.avg_count > 1
            av[c.channel] = not currently_on
            bench.configure({"ch_avg_on": tuple(av)})
        elif key_id in ("spec:avg", "scope:avg", "spec:avg_up", "scope:avg_up"):
            bench.configure({"avg_count": _clamp_step(VALID_AVGS, c.avg_count, +1)})
        elif key_id in ("spec:avg_dn", "scope:avg_dn"):
            bench.configure({"avg_count": _clamp_step(VALID_AVGS, c.avg_count, -1)})
        elif key_id in ("spec:avg_rst", "scope:avg_rst"):
            bench.configure({"avg_count": 1 if c.avg_count > 1 else 8})
        elif key_id == "act:reset_hold":
            bench.action("reset_hold")
        elif key_id == "act:reset_all":
            bench.action("reset_all")
        elif key_id == "act:auto_scale":
            bench.action("auto_scale")
        elif key_id == "spec:waterfall":
            bench.configure({"waterfall": not c.waterfall})
        elif key_id == "spec:peaks":
            bench.configure({"peaks_on": not c.peaks_on})
        elif key_id == "spec:fft":
            bench.configure({"fft_size": _cycle(VALID_FFT_SIZES, c.fft_size)})
        elif key_id == "spec:fft_dn":
            bench.configure({"fft_size": _clamp_step(VALID_FFT_SIZES, c.fft_size, -1)})
        elif key_id == "spec:fft_up":
            bench.configure({"fft_size": _clamp_step(VALID_FFT_SIZES, c.fft_size, +1)})
        elif key_id == "spec:win":
            bench.configure({"window": _cycle(VALID_WINDOWS, c.window)})
        elif key_id == "spec:win_dn":
            bench.configure({"window": _cycle(VALID_WINDOWS, c.window, -1)})
        elif key_id == "spec:win_up":
            bench.configure({"window": _cycle(VALID_WINDOWS, c.window, +1)})
        elif key_id == "spec:ref_dn":
            bench.configure({"ref_db": max(-60.0, c.ref_db - 5.0)})
        elif key_id == "spec:ref_up":
            bench.configure({"ref_db": min(20.0, c.ref_db + 5.0)})
        elif key_id == "spec:ref_zero":
            bench.configure({"ref_db": 0.0})
        elif key_id.startswith("spec:dbdiv:"):
            bench.configure({"db_div": int(key_id.split(":")[-1])})
        elif key_id == "spec:dbdiv":
            bench.configure({"db_div": _cycle(VALID_DB_DIVS, c.db_div)})
        elif key_id.startswith("spec:nz:") and bench.passband is None:
            bench.configure({"nz": int(key_id.split(":")[-1])})
        elif key_id == "spec:nz" and bench.passband is None:
            bench.configure({"nz": _cycle(VALID_NZ, c.nz)})
        elif key_id == "act:peak_search":
            bench.action("peak_search")
        elif key_id == "act:next_peak":
            bench.action("next_peak")
        elif key_id == "ui:cursors":
            bench.configure({"cursors": not c.cursors})
        elif key_id == "ui:rate_dn":
            bench.configure({"display_hz": _clamp_step(VALID_DISPLAY_HZ, c.display_hz, -1)})
        elif key_id == "ui:rate_up":
            bench.configure({"display_hz": _clamp_step(VALID_DISPLAY_HZ, c.display_hz, +1)})
        elif key_id == "ui:rate_rst":
            bench.configure({"display_hz": 30})
        elif key_id in ("spec:fullspan", "spec:fullspan_btn"):
            bench.configure({"left": 0.0, "right": 1.0})
        elif key_id == "spec:zoom_in":
            self._zoom_spec(bench, 0.5, 0.5)
        elif key_id == "spec:zoom_out":
            self._zoom_spec(bench, 2.0, 0.5)
        elif key_id == "spec:pan_l":
            span = c.right - c.left
            shift = min(c.left, span * 0.2)
            bench.configure({"left": c.left - shift, "right": c.right - shift})
        elif key_id == "spec:pan_r":
            span = c.right - c.left
            shift = min(1.0 - c.right, span * 0.2)
            bench.configure({"left": c.left + shift, "right": c.right + shift})
        elif key_id == "spec:clr_mkrs":
            bench.configure({"marker_a": None, "marker_b": None})
        elif key_id == "scope:gain_dn":
            g = list(c.ch_gains)
            g[c.channel] = _clamp_step(VALID_GAINS, g[c.channel], -1)
            bench.configure({"ch_gains": tuple(g)})
        elif key_id == "scope:gain_up":
            g = list(c.ch_gains)
            g[c.channel] = _clamp_step(VALID_GAINS, g[c.channel], +1)
            bench.configure({"ch_gains": tuple(g)})
        elif key_id == "scope:gain_rst":
            g = list(c.ch_gains)
            g[c.channel] = 1
            bench.configure({"ch_gains": tuple(g)})
        elif key_id == "scope:span_dn":
            bench.configure({"span": _clamp_step(VALID_SPANS, c.span, -1)})
        elif key_id == "scope:span_up":
            bench.configure({"span": _clamp_step(VALID_SPANS, c.span, +1)})
        elif key_id == "scope:span_mid":
            bench.configure({"span": 512})
        elif key_id.startswith("scope:tsrc:"):
            bench.configure({"trig_src": int(key_id.split(":")[-1])})
        elif key_id.startswith("scope:tmode:"):
            bench.configure({"trig_mode": key_id.split(":")[-1]})
        elif key_id.startswith("scope:edge:"):
            bench.configure({"edge": key_id.split(":")[-1]})
        elif key_id == "scope:lvl_zero":
            bench.configure({"level": 0.0})
        elif key_id == "scope:lvl_dn":
            step = 0.05 / c.ch_gains[c.trig_src]
            bench.configure({"level": max(-0.99, round(c.level - step, 4))})
        elif key_id == "scope:lvl_up":
            step = 0.05 / c.ch_gains[c.trig_src]
            bench.configure({"level": min(0.99, round(c.level + step, 4))})
        elif key_id == "scope:hpos_l":
            bench.configure({"h_pos": max(-0.45, round(c.h_pos - 0.05, 3))})
        elif key_id == "scope:hpos_r":
            bench.configure({"h_pos": min(0.45, round(c.h_pos + 0.05, 3))})
        elif key_id in ("scope:hpos_zero", "scope:hpos_zero_btn"):
            bench.configure({"h_pos": 0.0})
        elif key_id == "scope:env":
            bench.configure({"envelope_mode": not c.envelope_mode})
        elif key_id == "scope:math_cycle":
            bench.configure({"math": _cycle(VALID_MATH, c.math)})
        elif key_id.startswith("scope:math:"):
            bench.configure({"math": key_id.split(":")[-1]})
        elif key_id == "scope:off_dn":
            off = list(c.ch_offsets)
            off[c.channel] = max(-4.0, round(off[c.channel] - 0.5, 2))
            bench.configure({"ch_offsets": tuple(off)})
        elif key_id == "scope:off_up":
            off = list(c.ch_offsets)
            off[c.channel] = min(4.0, round(off[c.channel] + 0.5, 2))
            bench.configure({"ch_offsets": tuple(off)})
        elif key_id in ("scope:off_zero", "scope:off_zero_btn"):
            off = list(c.ch_offsets)
            off[c.channel] = 0.0
            bench.configure({"ch_offsets": tuple(off)})
        elif key_id == "scope:ho_dn":
            bench.configure({"holdoff": _clamp_step(HOLDOFF_STEPS, c.holdoff, -1)})
        elif key_id == "scope:ho_up":
            bench.configure({"holdoff": _clamp_step(HOLDOFF_STEPS, c.holdoff, +1)})
        elif key_id == "scope:ho_zero":
            bench.configure({"holdoff": 0})
        elif key_id.startswith("xy:x:"):
            bench.configure({"xy_pair": (int(key_id.split(":")[-1]), c.xy_pair[1])})
        elif key_id.startswith("xy:y:"):
            bench.configure({"xy_pair": (c.xy_pair[0], int(key_id.split(":")[-1]))})
        elif key_id == "xy:swap":
            bench.configure({"xy_pair": (c.xy_pair[1], c.xy_pair[0])})

    @staticmethod
    def _zoom_spec(bench, factor, anchor_u):
        c = bench.controls
        span = c.right - c.left
        center = c.left + span * anchor_u
        new_span = max(0.002, min(1.0, span * factor))
        left = max(0.0, min(1.0 - new_span, center - new_span * anchor_u))
        right = min(1.0, left + new_span)
        try:
            bench.configure({"left": left, "right": right})
        except ValueError:
            pass

    def _level_from_y(self, bench, py):
        c = bench.controls
        g = c.ch_gains[c.trig_src]
        off = c.ch_offsets[c.trig_src]
        vdiv = 0.25 / g
        top = (GRID_VDIVS / 2 - off) * vdiv
        bot = (-GRID_VDIVS / 2 - off) * vdiv
        u = max(0.0, min(1.0, (py - PLOT_Y) / PLOT_H))
        return max(-0.99, min(0.99, round(top - (top - bot) * u, 4)))

    def handle_event(self, bench, ev):
        """Process one evdev InputEvent. Returns ('ctrl'|'ui'|'move'|None)."""
        c = bench.controls
        tab = self.active_tab(c.view)
        pw = plot_width(self.menu_open)
        fs = bench.capture.fs if bench.capture else None
        keys = softkeys(c, bench.views, bench.passband, tab=tab, menu_open=self.menu_open, fs=fs)

        if ev.kind == "move":
            self.pointer = (ev.x, ev.y)
            old_hover = self.hover_id
            self.hover_id = next((k.id for k in keys if not k.disabled and k.contains(ev.x, ev.y)), None)
            if self.dragging_trig and c.view == "scope":
                bench.configure({"level": self._level_from_y(bench, ev.y)})
                return "ctrl"
            return "ui" if self.hover_id != old_hover else "move"

        if ev.kind == "up":
            self.dragging_trig = False
            return None

        if ev.kind == "down":
            self.pointer = (ev.x, ev.y)
            for k in keys:
                if not k.disabled and k.contains(ev.x, ev.y):
                    before_ui = (self.menu_open, self.tabs.get(c.view))
                    self.apply_softkey(bench, k.id, right_click=(ev.button == 2))
                    after_ui = (self.menu_open, self.tabs.get(bench.controls.view))
                    return "ui" if after_ui != before_ui and bench.controls == c else "ctrl"
            # Trigger arrow drag on right edge of scope plot
            if (c.view == "scope" and PLOT_X + pw - 22 <= ev.x <= PLOT_X + pw + 34
                    and PLOT_Y <= ev.y <= PLOT_Y + PLOT_H):
                self.dragging_trig = True
                bench.configure({"level": self._level_from_y(bench, ev.y)})
                return "ctrl"
            # Click inside spectrum plot places Marker A (Shift / Right-click -> Delta Marker B)
            spec_h = SPEC_WF_H if c.waterfall else PLOT_H
            if (c.view == "spectrum" and bench.capture is not None
                    and PLOT_X <= ev.x <= PLOT_X + pw and PLOT_Y <= ev.y <= PLOT_Y + spec_h):
                (low, high), _, _ = effective_band(bench.capture.fs, c, bench.passband)
                f0 = low + (high - low) * c.left
                f1 = low + (high - low) * c.right
                u = (ev.x - PLOT_X) / pw
                f_hz = f0 + (f1 - f0) * u
                if ev.shift or ev.button == 2:
                    bench.configure({"marker_b": f_hz})
                else:
                    bench.configure({"marker_a": f_hz})
                return "ctrl"
            return None

        if ev.kind == "wheel":
            if PLOT_X <= ev.x <= PLOT_X + pw and PLOT_Y <= ev.y <= PLOT_Y + PLOT_H:
                if c.view == "spectrum":
                    u = (ev.x - PLOT_X) / pw
                    self._zoom_spec(bench, 0.7 if ev.delta > 0 else 1.43, u)
                    return "ctrl"
                if c.view in ("scope", "xy"):
                    step = -1 if ev.delta > 0 else +1
                    bench.configure({"span": _clamp_step(VALID_SPANS, c.span, step)})
                    return "ctrl"
            return None

        if ev.kind == "key":
            k = ev.key
            if k == "space":
                self.apply_softkey(bench, "acq:runstop")
            elif k == "s":
                self.apply_softkey(bench, "acq:single")
            elif k == "f":
                self.apply_softkey(bench, "acq:force")
            elif k == "v":
                avail = [v for v in ("spectrum", "scope", "xy", "network") if v in bench.views]
                bench.configure({"view": _cycle(avail, c.view)})
            elif k in ("1", "2", "3", "4"):
                self.apply_softkey(bench, f"ch:{int(k) - 1}")
            elif k == "m":
                self.apply_softkey(bench, "spec:max_hold" if c.view == "spectrum" else "scope:env")
            elif k == "n":
                if c.view == "spectrum":
                    self.apply_softkey(bench, "spec:min_hold")
            elif k == "a":
                self.apply_softkey(bench, "spec:avg_up")
            elif k == "r":
                self.apply_softkey(bench, "act:reset_hold")
            elif k == "p":
                self.apply_softkey(bench, "act:peak_search")
            elif k == "c":
                self.apply_softkey(bench, "ui:cursors")
            elif k == "w":
                if c.view == "spectrum":
                    self.apply_softkey(bench, "spec:waterfall")
            elif k == "tab":
                tabs = [t[0] for t in MODE_TABS.get(c.view, MODE_TABS["spectrum"])]
                self.tabs[c.view] = _cycle(tabs, tab)
                return "ui"
            elif k == "h":
                self.menu_open = not self.menu_open
                return "ui"
            elif k == "+":
                self.apply_softkey(bench, "spec:zoom_in" if c.view == "spectrum" else "scope:span_dn")
            elif k == "-":
                self.apply_softkey(bench, "spec:zoom_out" if c.view == "spectrum" else "scope:span_up")
            elif k == "up":
                self.apply_softkey(bench, "scope:lvl_up" if c.view == "scope" else "spec:ref_up")
            elif k == "down":
                self.apply_softkey(bench, "scope:lvl_dn" if c.view == "scope" else "spec:ref_dn")
            elif k == "left":
                if c.view == "spectrum":
                    span = c.right - c.left
                    shift = min(c.left, span * 0.15)
                    bench.configure({"left": c.left - shift, "right": c.right - shift})
                elif c.view == "scope":
                    self.apply_softkey(bench, "scope:hpos_l")
            elif k == "right":
                if c.view == "spectrum":
                    span = c.right - c.left
                    shift = min(1.0 - c.right, span * 0.15)
                    bench.configure({"left": c.left + shift, "right": c.right + shift})
                elif c.view == "scope":
                    self.apply_softkey(bench, "scope:hpos_r")
            elif k == "esc":
                bench.configure({"left": 0.0, "right": 1.0, "marker_a": None, "marker_b": None})
            else:
                return None
            return "ctrl"
        return None


# --- Fast RGB565 Primitive Helpers ---

def _outline_rect(buf, x, y, w, h, color):
    fill_rect(buf, x, y, w, 1, color)
    fill_rect(buf, x, y + h - 1, w, 1, color)
    fill_rect(buf, x, y, 1, h, color)
    fill_rect(buf, x + w - 1, y, 1, h, color)


def _draw_softkey(buf, k, hovered=False):
    """Draw one 3-tier softkey/card/tab/stepper directly into RGB565 buffer (< 0.05 ms)."""
    x, y, w, h = k.x, k.y, k.w, k.h
    if k.kind == "mode":
        bg = BTN_ON if k.active else (BTN_HOVER if hovered else BAR_WELL)
        fill_rect(buf, x, y, w, h, bg)
        if k.active:
            fill_rect(buf, x, y + h - 2, w, 2, k.accent)
        elif hovered:
            _outline_rect(buf, x, y, w, h, BORDER_HI)
        draw_text(buf, x + w // 2, y + 7, k.label, TEXT if k.active else MUTED,
                  style="sans_bold", size=13, align="center")
        return

    if k.kind == "acq":
        if k.id == "acq:runstop":
            bg = (0x103420 if k.active else 0x3A1418) if not hovered else (0x16442A if k.active else 0x4A1B20)
            fill_rect(buf, x, y, w, h, bg)
            _outline_rect(buf, x, y, w, h, k.accent)
            draw_text(buf, x + w // 2, y + 7, k.label, k.accent, style="sans_bold", size=13, align="center")
            return
        bg = (0x34240A if k.active else (BTN_HOVER if hovered else BTN))
        fill_rect(buf, x, y, w, h, bg)
        _outline_rect(buf, x, y, w, h, k.accent if k.active else (BORDER_HI if hovered else BORDER))
        draw_text(buf, x + w // 2, y + 7, k.label, k.accent if k.active else TEXT,
                  style="sans_bold", size=12, align="center")
        return

    if k.kind == "menu":
        bg = BTN_HOVER if hovered else (CARD_SEL if k.active else BTN)
        fill_rect(buf, x, y, w, h, bg)
        _outline_rect(buf, x, y, w, h, ACCENT if hovered else BORDER)
        draw_text(buf, x + w // 2, y + 7, k.label, TEXT if k.active else MUTED,
                  style="sans_bold", size=12, align="center")
        return

    if k.kind == "card":
        bg = CARD_SEL if (k.selected or hovered) else CARD
        fill_rect(buf, x, y, w, h, bg)
        # 3px colored top bar (Tektronix MSO / Keysight channel dock signature)
        top_clr = k.accent if k.active else BORDER_HI
        fill_rect(buf, x, y, w, 3, top_clr)
        bclr = k.accent if k.selected else (BORDER_HI if hovered else BORDER)
        fill_rect(buf, x, y + h - 1, w, 1, bclr)
        fill_rect(buf, x, y + 3, 1, h - 3, bclr)
        fill_rect(buf, x + w - 1, y + 3, 1, h - 3, bclr)
        draw_text(buf, x + 10, y + 12, k.label, k.accent if k.active else MUTED,
                  style="sans_bold", size=15, align="left")
        if k.active and k.selected:
            fill_rect(buf, x + w - 18, y + 14, 7, 7, k.accent)
        val_sz = 14 if len(k.value) <= 8 else (12 if len(k.value) <= 10 else 10)
        draw_text(buf, x + 10, y + 43, k.value, TEXT if k.active else DIM,
                  style="mono_bold", size=val_sz, align="left")
        sub_clr = STOP_CLR if "CLIP" in k.sub else (WARN if "TRIG" in k.sub else MUTED)
        draw_text(buf, x + 10, y + 78, k.sub, sub_clr, style="sans_bold", size=11, align="left")
        return

    if k.kind == "tab":
        bg = CARD_SEL if k.active else (BTN_HOVER if hovered else RAIL_BG)
        fill_rect(buf, x, y, w, h, bg)
        fill_rect(buf, x, y + h - 2, w, 2, k.accent if k.active else BORDER)
        draw_text(buf, x + w // 2, y + 9, k.label, TEXT if k.active else MUTED,
                  style="sans_bold", size=12, align="center")
        return

    if k.kind == "toggle":
        bg = CARD_SEL if k.active else (BTN_HOVER if hovered else CARD)
        fill_rect(buf, x, y, w, h, bg)
        _outline_rect(buf, x, y, w, h, k.accent if k.active else (BORDER_HI if hovered else BORDER))
        draw_text(buf, x + 11, y + (h - 15) // 2, k.label, TEXT if k.active else MUTED,
                  style="sans_bold", size=12, align="left")
        # Status pill on right
        pw, ph = 48, 22
        px, py = x + w - pw - 9, y + (h - ph) // 2
        pbg = 0x162E44 if k.active else BAR_WELL
        fill_rect(buf, px, py, pw, ph, pbg)
        _outline_rect(buf, px, py, pw, ph, k.accent if k.active else BORDER)
        draw_text(buf, px + pw // 2, py + 4, k.value, k.accent if k.active else DIM,
                  style="mono_bold", size=11, align="center")
        return

    if k.kind == "step_btn":
        bg = BTN_HOVER if hovered else BTN
        fill_rect(buf, x, y, w, h, bg)
        _outline_rect(buf, x, y, w, h, k.accent if hovered else BORDER_HI)
        draw_text(buf, x + w // 2, y + 7, k.label, TEXT, style="mono_bold", size=17, align="center")
        return

    if k.kind == "step_val":
        bg = CARD_SEL if k.active else (BTN_HOVER if hovered else BAR_WELL)
        fill_rect(buf, x, y, w, h, bg)
        _outline_rect(buf, x, y, w, h, k.accent if (k.active or hovered) else BORDER)
        draw_text(buf, x + w // 2, y + 10, k.label, k.accent if k.active else TEXT,
                  style="mono_bold", size=12, align="center")
        return

    if k.kind == "seg":
        if k.disabled:
            bg = BAR_WELL
            fg = k.accent if k.active else DIM
            bclr = k.accent if k.active else BORDER
        else:
            bg = BTN_ON if k.active else (BTN_HOVER if hovered else BTN)
            fg = k.accent if k.active else (TEXT if hovered else MUTED)
            bclr = k.accent if k.active else (BORDER_HI if hovered else BORDER)
        fill_rect(buf, x, y, w, h, bg)
        _outline_rect(buf, x, y, w, h, bclr)
        if k.active:
            fill_rect(buf, x, y + h - 2, w, 2, k.accent)
        draw_text(buf, x + w // 2, y + 9, k.label, fg, style="sans_bold", size=12, align="center")
        return

    # Default action button
    bg = BTN_ON if k.active else (BTN_HOVER if hovered else BTN)
    fill_rect(buf, x, y, w, h, bg)
    _outline_rect(buf, x, y, w, h, k.accent if (k.active or hovered) else BORDER_HI)
    draw_text(buf, x + w // 2, y + (h - 15) // 2, k.label,
              k.accent if k.active else TEXT, style="sans_bold", size=12, align="center")


# --- Plot Graticule & Vector Trace Helpers (local plot-canvas coordinates) ---

def _draw_graticule(c, x, y, w, h, hdivs=GRID_HDIVS, vdivs=GRID_VDIVS):
    """Authentic benchtop 10x8 graticule with 5x center-axis subdivision ticks."""
    c.rect(x, y, w, h, PLOT_BG)
    mid_x = x + w // 2
    mid_y = y + h // 2
    for k in range(1, hdivs):
        gx = x + w * k // hdivs
        c.rect(gx, y, 1, h, GRID_MAJ if k == hdivs // 2 else GRID)
    for k in range(1, vdivs):
        gy = y + h * k // vdivs
        c.rect(x, gy, w, 1, GRID_MAJ if k == vdivs // 2 else GRID)
    # Fine 5-subdivision tick marks along center horizontal and vertical axes
    sub_x = hdivs * 5
    for k in range(1, sub_x):
        if k % 5 == 0:
            continue
        tx = x + w * k // sub_x
        c.rect(tx, mid_y - 3, 1, 7, GRID_TICK)
    sub_y = vdivs * 5
    for k in range(1, sub_y):
        if k % 5 == 0:
            continue
        ty = y + h * k // sub_y
        c.rect(mid_x - 3, ty, 7, 1, GRID_TICK)
    # Crisp outer border
    c.rect(x, y, w, 1, BORDER_HI)
    c.rect(x, y + h - 1, w, 1, BORDER_HI)
    c.rect(x, y, 1, h, BORDER_HI)
    c.rect(x + w - 1, y, 1, h, BORDER_HI)


def _draw_trace(c, data, low, high, x, y, w, h, color, width=1.6, axis_x=None, detector="minmax", dash=None):
    if data is None or data.size < 2:
        return
    if detector in ("max", "min") and data.size > w:
        edges = np.linspace(0, data.size, w + 1, dtype=int)
        vals = (np.maximum.reduceat(data, edges[:-1]) if detector == "max"
                else np.minimum.reduceat(data, edges[:-1]))
        idx = (edges[:-1] + edges[1:] - 1) // 2
    else:
        idx, vals = envelope(data, w)
    if axis_x is None:
        u = idx / (data.size - 1)
    else:
        denom = float(axis_x[-1] - axis_x[0]) or 1.0
        u = (axis_x[idx] - axis_x[0]) / denom
    px = (x + w * u).astype(np.float32)
    py = (y + h * np.clip((high - vals) / max(high - low, 1e-12), 0.0, 1.0)).astype(np.float32)
    if dash and px.size >= 64 and (w / px.size) < 4.0:
        idx_mod = np.arange(px.size)
        if dash == "dash":
            gaps = (idx_mod % 10) >= 6
        elif dash == "dashdot":
            m = idx_mod % 16
            gaps = ((m >= 8) & (m < 11)) | (m >= 13)
        else:  # dot
            gaps = (idx_mod % 8) >= 3
        py = py.copy()
        py[gaps] = np.nan
    c.path(px, py, color, width=width)


def _draw_diamond(c, cx, cy, r, color):
    xs = [cx, cx + r, cx, cx - r, cx]
    ys = [cy - r, cy, cy + r, cy, cy - r]
    c.path(xs, ys, color, width=1.8)


def _draw_dashed_v(c, x, y, h, color):
    for yy in range(int(y), int(y + h), 10):
        c.rect(int(x), yy, 1, min(5, int(y + h) - yy), color)


def _draw_dashed_h(c, x, y, w, color):
    for xx in range(int(x), int(x + w), 10):
        c.rect(xx, int(y), min(5, int(x + w) - xx), 1, color)


_PLOT_BG_565 = (rgb565(PLOT_BG), rgb565(GRID), rgb565(GRID_MAJ), rgb565(GRID_TICK))


def _overlay_pl_density(buf, hist, x, y, w, h):
    """Overlay hardware 2D DPX/DPO hit-density matrix `(cols, rows)` onto RGB565 plot background."""
    if hist is None or hist.ndim != 2 or not np.any(hist):
        return
    cols, rows = hist.shape
    ix = (np.arange(w, dtype=np.int32) * cols) // max(1, w)
    iy = (np.arange(h, dtype=np.int32) * rows) // max(1, h)
    # hist is indexed [x, y]; transpose slice to [y, x] matching RGB565 buf[y, x]
    grid = hist[ix[None, :], iy[:, None]]
    mask = grid > 0
    if not np.any(mask):
        return
    q = np.minimum(255, 24 + (grid.astype(np.int32) << 2)).astype(np.uint8)
    region = buf[y : y + h, x : x + w]
    bg_mask = mask & (
        (region == _PLOT_BG_565[0]) | (region == _PLOT_BG_565[1])
        | (region == _PLOT_BG_565[2]) | (region == _PLOT_BG_565[3])
    )
    if np.any(bg_mask):
        region[bg_mask] = waterfall_lut_rgb565()[q[bg_mask]]


def _draw_plot_legend(buf, x, y, items):
    """Draw a sleek single-line inline trace legend with matching color & stroke swatches.

    items: list of (label, rgb, kind) where kind in ('solid', 'dash', 'dot').
    Returns bounding rect (x, y, w, h) for peak-label collision avoidance.
    """
    if not items:
        return None
    swatch_w = 14
    gap = 12
    widths = [measure_text(lbl, style="sans_bold", size=11)[0] for lbl, _, _ in items]
    total_w = 10 + sum(swatch_w + 5 + lw + gap for lw in widths) - gap + 10
    h = 22
    fill_rect(buf, x, y, total_w, h, 0x0A111C)
    _outline_rect(buf, x, y, total_w, h, BORDER_HI)
    cx = x + 10
    mid_y = y + h // 2
    for (lbl, rgb, kind), lw in zip(items, widths):
        if kind == "solid":
            fill_rect(buf, cx, mid_y - 1, swatch_w, 2, rgb)
        elif kind == "dash":
            fill_rect(buf, cx, mid_y - 1, 5, 2, rgb)
            fill_rect(buf, cx + 8, mid_y - 1, 6, 2, rgb)
        elif kind == "dashdot":
            fill_rect(buf, cx, mid_y - 1, 7, 2, rgb)
            fill_rect(buf, cx + 10, mid_y - 1, 2, 2, rgb)
        else:
            for dx in (0, 5, 10):
                fill_rect(buf, cx + dx, mid_y - 1, 2, 2, rgb)
        draw_text(buf, cx + swatch_w + 5, y + 4, lbl, rgb, style="sans_bold", size=11, align="left")
        cx += swatch_w + 5 + lw + gap
    return (x, y, total_w, h)


def place_peak_labels(peaks, f0, fspan, top_db, bot_db, px0, py0, pw, ph, avoid=()):
    """Compute collision-free screen coordinates (px, py, lx, ly, bw, bh, label) for M1..M4."""
    placed = list(avoid)
    out = []
    db_span = max(top_db - bot_db, 1.0)
    for idx_p, pk in enumerate(peaks[:4]):
        px = px0 + pw * (pk["freq_hz"] - f0) / max(fspan, 1.0)
        py = py0 + ph * max(0.0, min(1.0, (top_db - pk["db"]) / db_span))
        lbl = f"M{idx_p + 1} {pk['freq_hz'] / 1e6:.2f}M"
        lw, lh = measure_text(lbl, style="mono_bold", size=11)
        bw, bh = lw + 10, lh + 4
        candidates = (
            (px - bw / 2, py - bh - 7),
            (px + 9, py - bh / 2),
            (px - bw - 9, py - bh / 2),
            (px - bw / 2, py + 9),
            (px - bw / 2, py - 2 * bh - 10),
            (px + 9, py - bh - 12),
            (px - bw - 9, py - bh - 12),
            (px - bw / 2, py + bh + 12),
            (px + 9, py + 9),
        )
        chosen = None
        for cx, cy in candidates:
            lx = int(round(max(px0 + 6, min(px0 + pw - bw - 6, cx))))
            ly = int(round(max(py0 + 6, min(py0 + ph - bh - 6, cy))))
            if not any(lx < ox + ow + 6 and lx + bw + 6 > ox and ly < oy + oh + 3 and ly + bh + 3 > oy
                       for ox, oy, ow, oh in placed):
                chosen = (lx, ly)
                break
        if chosen is None:
            lx = int(round(max(px0 + 6, min(px0 + pw - bw - 6, px - bw / 2))))
            ly = int(round(max(py0 + 34, min(py0 + ph - bh - 6, py0 + 34 + idx_p * (bh + 4)))))
            chosen = (lx, ly)
        placed.append((chosen[0], chosen[1], bw, bh))
        out.append((px, py, chosen[0], chosen[1], bw, bh, lbl))
    return out


class SceneRenderer:
    """Accelerated double-buffered 1920x1080 scene renderer with static chrome & hover caching.

    - Rebuilds `chrome_buf` ONLY when Controls/layout/tab/clip change (0 ms/frame steady state).
    - Redraws ONLY old & new hovered button rects when hover changes (< 0.15 ms).
    - Uses a tight plot-only RGB565 Canvas copied directly into the plot rect via `pixels_into`.
    - Never draws the mouse cursor into `scene_buf`; Main 60 Hz DRM compositor stamps it cleanly.
    """

    def __init__(self):
        self._plot_canvas = Canvas(PLOT_W_FULL, PLOT_H)
        self._chrome_buf = np.zeros((SCREEN_H, SCREEN_W), dtype=np.uint16)
        self._bufs = (
            np.zeros((SCREEN_H, SCREEN_W), dtype=np.uint16),
            np.zeros((SCREEN_H, SCREEN_W), dtype=np.uint16),
            np.zeros((SCREEN_H, SCREEN_W), dtype=np.uint16),
        )
        self._front = 0
        self._chrome_key = None
        self._keys = []
        self._key_by_id = {}
        self._chrome_gen = 0
        self._ui_gen = 0
        self._dyn_gen = 0
        self._buf_chrome_gen = [-1, -1, -1]
        self._buf_hover_id = [None, None, None]
        self._buf_snap_key = [None, None, None]
        self._ui_dirty_log = []  # recent (ui_gen, [rects]) for exact multi-slot compositor sync
        self.chrome_rebuilds = 0
        self.hover_only_renders = 0
        self.dynamic_renders = 0

    @property
    def front_buffer(self):
        return self._bufs[self._front]

    def _build_chrome(self, config, views, fs, passband, clip, tx_enabled, tab, menu_open, net_bounds=None):
        buf = self._chrome_buf
        fill_rect(buf, 0, 0, SCREEN_W, SCREEN_H, BG)

        # --- TIER 1: Top Instrument Application Bar ---
        fill_rect(buf, 0, 0, SCREEN_W, TOP_H, BAR)
        fill_rect(buf, 0, TOP_H, SCREEN_W, 1, BORDER)
        # Wordmark + icon bars
        for i, bh in enumerate((9, 18, 26, 15, 10)):
            fill_rect(buf, 14 + 6 * i, 23 - bh // 2, 3, bh, ACCENT)
        draw_text(buf, 50, 12, "sScope", TEXT, style="sans_bold", size=19, align="left")
        fill_rect(buf, 134, 9, 1, 28, BORDER_HI)
        # Mode switcher container well
        avail = [v for v in ("spectrum", "scope", "xy", "network") if v in views]
        mode_w = sum({"spectrum": 96, "scope": 72, "xy": 46, "network": 58}[v] + 4 for v in avail) + 4
        fill_rect(buf, 144, 5, mode_w, 36, BAR_WELL)
        _outline_rect(buf, 144, 5, mode_w, 36, BORDER)
        # Right transport cluster dividers
        fill_rect(buf, 1462, 9, 1, 28, BORDER_HI)
        fill_rect(buf, 1774, 9, 1, 28, BORDER_HI)

        # --- TIER 2: Bottom Channel Dock & Measurement Card Shell ---
        fill_rect(buf, 0, DOCK_Y, SCREEN_W, DOCK_H, BAR)
        fill_rect(buf, 0, DOCK_Y, SCREEN_W, 1, BORDER)
        mw = meas_width(menu_open)
        fill_rect(buf, MEAS_X, MEAS_Y, mw, MEAS_H, CARD)
        _outline_rect(buf, MEAS_X, MEAS_Y, mw, MEAS_H, BORDER)
        # Subtle column separators inside 4-col measurement grid
        col_w = mw // 4
        for col in range(1, 4):
            fill_rect(buf, MEAS_X + col * col_w, MEAS_Y + 10, 1, MEAS_H - 20, BORDER)
        fill_rect(buf, MEAS_X + 12, MEAS_Y + MEAS_H // 2, mw - 24, 1, 0x182334)

        # --- TIER 3: Right Contextual Inspector Shell ---
        if menu_open:
            fill_rect(buf, RAIL_X, TOP_H + 1, RAIL_W, SCREEN_H - TOP_H - 1, RAIL_BG)
            fill_rect(buf, RAIL_X, TOP_H + 1, 1, SCREEN_H - TOP_H - 1, BORDER)
            sections, _ = _inspector_sections(config, tab, fs=fs, passband=passband)
            for sy, title in sections:
                draw_text(buf, RAIL_X + 14, sy, title, DIM, style="sans_bold", size=10, align="left")
            if config.view == "network":
                draw_text(buf, RAIL_X + 16, 118, "TWO-PORT VNA MODE", ACCENT, style="sans_bold", size=13)
                draw_text(buf, RAIL_X + 16, 142, "50 Ω Reference Impedance", MUTED, style="sans", size=12)
                draw_text(buf, RAIL_X + 16, 164, "Top: Magnitude (dB)", MUTED, style="sans", size=12)
                draw_text(buf, RAIL_X + 16, 184, "Bottom: Phase (deg)", MUTED, style="sans", size=12)
            # Subtle hotkey footer
            fill_rect(buf, RAIL_X + 12, 1000, RAIL_W - 24, 1, BORDER)
            draw_text(buf, RAIL_X + 14, 1010, "Space Run/Stop · S Single · V Mode", DIM, style="sans", size=10)
            draw_text(buf, RAIL_X + 14, 1028, "1-4 Ch · M/N Hold · A Avg · W WF", DIM, style="sans", size=10)
            draw_text(buf, RAIL_X + 14, 1046, "Tab Panel · H Menu · Wheel Zoom", DIM, style="sans", size=10)

        # Draw all static interactive controls (unhovered baseline)
        keys = softkeys(config, views, passband, tab=tab, menu_open=menu_open, fs=fs, clipped_flags=clip)
        for k in keys:
            _draw_softkey(buf, k, hovered=False)

        # Static axis ticks & margin pointers around plot box (depend ONLY on Controls/layout!)
        pw = plot_width(menu_open)
        if config.view == "spectrum" and fs:
            top_db = config.ref_db
            spec_h = SPEC_WF_H if config.waterfall else PLOT_H
            for k in range(GRID_VDIVS + 1):
                gy = PLOT_Y + spec_h * k // GRID_VDIVS
                val = top_db - k * config.db_div
                draw_text(buf, PLOT_X - 8, gy - 7, f"{val:.0f}", MUTED, style="mono", size=12, align="right")
            draw_text(buf, 12, PLOT_Y - 18, "dBFS", MUTED, style="sans_bold", size=11, align="left")

            (lo, hi), nz, phys = effective_band(fs, config, passband)
            f0_m = (lo + (hi - lo) * config.left) / 1e6
            f1_m = (lo + (hi - lo) * config.right) / 1e6
            tick_y = PLOT_Y + PLOT_H + 6
            for k in range(0, GRID_HDIVS + 1, 2):
                gx = PLOT_X + pw * k // GRID_HDIVS
                fv = f0_m + (f1_m - f0_m) * k / GRID_HDIVS
                al = "right" if (k == GRID_HDIVS and not menu_open) else "center"
                draw_text(buf, gx, tick_y, f"{fv:.2f}", MUTED, style="mono", size=12, align=al)
            axis_lbl = (f"{'FILTERED RF' if phys else ('ASSUMED NZ' + str(nz) if nz > 1 else 'FOLDED')} MHz   "
                        f"CF {(f0_m + f1_m) / 2:.2f} MHz   SPAN {f1_m - f0_m:.2f} MHz")
            draw_text(buf, PLOT_X + pw // 2, tick_y + 18, axis_lbl, DIM, style="sans_bold", size=11, align="center")

        elif config.view == "scope" and fs:
            # Active channel Y ticks
            ag = config.ch_gains[config.channel]
            ao = config.ch_offsets[config.channel]
            vdiv = 0.25 / ag
            top = (GRID_VDIVS / 2 - ao) * vdiv
            for k in range(GRID_VDIVS + 1):
                gy = PLOT_Y + PLOT_H * k // GRID_VDIVS
                val = top - k * vdiv
                draw_text(buf, PLOT_X - 30, gy - 6, f"{val:+.2f}", CH_COLORS[config.channel],
                          style="mono", size=11, align="right")
            draw_text(buf, 12, PLOT_Y - 18, "FS", CH_COLORS[config.channel], style="sans_bold", size=11, align="left")
            # Left-edge filled ground badges (1▸..4▸)
            enabled = [i for i in range(4) if config.channels[i]] or [config.channel]
            for i in reversed(enabled):
                g = config.ch_gains[i]
                off = config.ch_offsets[i]
                vd = 0.25 / g
                t_i = (GRID_VDIVS / 2 - off) * vd
                b_i = (-GRID_VDIVS / 2 - off) * vd
                gy = int(round(PLOT_Y + PLOT_H * max(0.0, min(1.0, (t_i - 0.0) / (t_i - b_i)))))
                fill_rect(buf, PLOT_X - 24, gy - 8, 22, 16, CH_COLORS[i])
                draw_text(buf, PLOT_X - 13, gy - 7, f"{i + 1}▸", 0x05090F,
                          style="sans_bold", size=11, align="center")
            # Top trigger H-pos badge
            trig_u = max(0.0, min(1.0, 0.5 + config.h_pos))
            tx = int(round(PLOT_X + pw * trig_u))
            fill_rect(buf, tx - 10, PLOT_Y - 16, 20, 14, WARN)
            draw_text(buf, tx, PLOT_Y - 16, "▼T", 0x05090F, style="sans_bold", size=10, align="center")
            # Right-edge filled trigger level badge (◂T)
            tg = config.ch_gains[config.trig_src]
            toff = config.ch_offsets[config.trig_src]
            tvd = 0.25 / tg
            ttop = (GRID_VDIVS / 2 - toff) * tvd
            tbot = (-GRID_VDIVS / 2 - toff) * tvd
            ty = int(round(PLOT_Y + PLOT_H * max(0.0, min(1.0, (ttop - config.level) / (ttop - tbot)))))
            fill_rect(buf, PLOT_X + pw + 2, ty - 8, 22, 16, WARN)
            draw_text(buf, PLOT_X + pw + 13, ty - 7, "◂T", 0x05090F, style="sans_bold", size=11, align="center")
            # X ticks in ns relative to trigger
            trig_off = int(round(config.span * trig_u))
            t0_ns = -trig_off * 1e9 / fs
            t1_ns = (config.span - 1 - trig_off) * 1e9 / fs
            for k in range(0, GRID_HDIVS + 1, 2):
                gx = PLOT_X + pw * k // GRID_HDIVS
                tv = t0_ns + (t1_ns - t0_ns) * k / GRID_HDIVS
                al = "right" if (k == GRID_HDIVS and not menu_open) else "center"
                draw_text(buf, gx, PLOT_Y + PLOT_H + 6, f"{tv:+.1f} ns", MUTED, style="mono", size=12, align=al)
            tb_s = fmt_time(config.span / (fs * GRID_HDIVS)) + "/div"
            draw_text(buf, PLOT_X + pw // 2, PLOT_Y + PLOT_H + 24,
                      f"TIMEBASE {tb_s}   H-POS {config.h_pos:+.2f}   TRIG {CH_NAMES[config.trig_src]} {config.edge.upper()} {config.level:+.3f} FS",
                      DIM, style="sans_bold", size=11, align="center")

        elif config.view == "xy":
            xch, ych = config.xy_pair
            side = min(pw, PLOT_H)
            ox = PLOT_X + (pw - side) // 2
            draw_text(buf, ox + side // 2, PLOT_Y + side + 8,
                      f"X-AXIS: {CH_NAMES[xch]} ({ADC_NAMES[xch]}) · {config.ch_gains[xch]}x",
                      CH_COLORS[xch], style="sans_bold", size=12, align="center")

        elif config.view == "network":
            for k, lbl in ((0, "+10"), (1, "-10"), (2, "-30"), (3, "-50"), (4, "-70/180"),
                           (5, "+90"), (6, "0°"), (7, "-90"), (8, "-180")):
                draw_text(buf, PLOT_X - 8, PLOT_Y + PLOT_H * k // 8 - 7, lbl, MUTED,
                          style="mono", size=11, align="right")
            if net_bounds is not None:
                f0, f1 = net_bounds
                for k in range(0, GRID_HDIVS + 1, 2):
                    gx = PLOT_X + pw * k // GRID_HDIVS
                    fv = (f0 + (f1 - f0) * k / GRID_HDIVS) / 1e6
                    draw_text(buf, gx, PLOT_Y + PLOT_H + 6, f"{fv:.1f} MHz", MUTED,
                              style="mono", size=12, align="center")

        self._keys = keys
        self._key_by_id = {k.id: k for k in keys}
        self._chrome_gen += 1
        self.chrome_rebuilds += 1

    def _draw_dynamic(self, buf, snap, *, tx_enabled, menu_open, dp_fps, dsp_fps):
        config = snap["controls"]
        source = snap["source"]
        count = snap["frame"]
        fs = snap["fs"]
        passband = snap["passband"]
        trig_status = snap["trig_status"]
        clip = snap["clipped"]
        meas = snap["measurements"]
        cur_ro = snap["cursors_readout"]
        pw = plot_width(menu_open)
        mw = meas_width(menu_open)

        # 1. Dynamic Top Telemetry Strip (x = 462..1458)
        blit_rect(buf, self._chrome_buf, *TOP_DYN_RECT)
        # RX ONLY safety badge
        rx_bg = 0x0D2418 if not tx_enabled else 0x352108
        rx_fg = RUN_CLR if not tx_enabled else WARN
        fill_rect(buf, 468, 11, 74, 24, rx_bg)
        _outline_rect(buf, 468, 11, 74, 24, rx_fg)
        draw_text(buf, 505, 16, "RX ONLY" if not tx_enabled else "TX ARMED",
                  rx_fg, style="sans_bold", size=11, align="center")
        # Source badge
        src_fg = WARN if source == "DEMO" else ACCENT
        fill_rect(buf, 550, 11, 86, 24, CARD)
        _outline_rect(buf, 550, 11, 86, 24, BORDER_HI)
        draw_text(buf, 593, 16, source, src_fg, style="sans_bold", size=11, align="center")

        # Mode telemetry summary
        if config.view == "spectrum" and fs:
            (lo, hi), _, _ = effective_band(fs, config, passband)
            f0 = lo + (hi - lo) * config.left
            f1 = lo + (hi - lo) * config.right
            rbw_s = fmt_freq(meas["rbw_hz"]) if meas else "--"
            telem = f"{fs / 1e9:g} GS/s  │  CF {(f0 + f1) / 2e6:.1f} MHz  │  SPAN {(f1 - f0) / 1e6:.1f} MHz  │  RBW {rbw_s}"
        elif config.view == "scope" and fs:
            tb_s = fmt_time(config.span / (fs * GRID_HDIVS)) + "/div"
            telem = f"{fs / 1e9:g} GS/s  │  {tb_s}  │  {config.span} pts  │  {CH_NAMES[config.trig_src]} {config.edge.upper()} {config.level:+.2f}"
        elif config.view == "xy" and fs:
            xch, ych = config.xy_pair
            telem = f"{fs / 1e9:g} GS/s  │  XY {CH_NAMES[xch]} vs {CH_NAMES[ych]}  │  {config.span} pts"
        else:
            mode = snap["network"][2].upper() if snap["network"] else "VNA"
            npts = len(snap["network"][0]) if snap["network"] else 0
            telem = f"TWO-PORT VNA  │  {mode}  │  50 Ω  │  {npts} PTS"
        draw_text(buf, 648, 16, telem, TEXT, style="mono", size=12, align="left")

        # Trigger / Acquisition status pill
        running = config.run_mode == "run" and not config.hold
        st_clr = RUN_CLR if trig_status in ("TRIG", "LIVE") and running else (
            WARN if trig_status in ("AUTO", "WAIT") or config.run_mode == "single" else STOP_CLR)
        st_bg = 0x0E271A if st_clr == RUN_CLR else (0x34230A if st_clr == WARN else 0x341316)
        fill_rect(buf, 1252, 11, 88, 24, st_bg)
        _outline_rect(buf, 1252, 11, 88, 24, st_clr)
        st_lbl = "T'D" if trig_status == "TRIG" else ("STOP" if not running else trig_status)
        draw_text(buf, 1296, 16, st_lbl, st_clr, style="sans_bold", size=11, align="center")

        # Performance readout (DP / DSP FPS or frame counter)
        if dp_fps is not None or dsp_fps is not None:
            fps_s = f"{(dp_fps or 0):2.0f}dp {(dsp_fps or 0):2.0f}dsp"
        else:
            fps_s = f"#{count:06d}"
        draw_text(buf, 1450, 16, fps_s, MUTED, style="mono", size=12, align="right")

        # 2. Vector Plot Box (tight plot-only RGB565 Canvas -> pixels_into)
        c = self._plot_canvas
        plot_texts = []
        wf_blit = None

        if config.view == "spectrum":
            freq = snap["spec_freq"]
            live = snap["spec_live"]
            avg = snap["spec_avg"]
            mx = snap["spec_max"]
            mn = snap["spec_min"]
            hld = snap.get("spec_hold")
            hld_ok = snap.get("spec_hold_valid", (False, False, False, False))
            top_db = config.ref_db
            bot_db = config.spec_bottom_db
            spec_h = SPEC_WF_H if config.waterfall else PLOT_H
            if config.waterfall:
                c.rect(0, spec_h, pw, PLOT_H - spec_h, BG)
            _draw_graticule(c, 0, 0, pw, spec_h)

            enabled = [i for i in range(4) if config.channels[i]] or [config.channel]
            legend_items = []
            for i in enabled:
                avg_on = config.ch_avg_on[i] and config.avg_count > 1 and avg is not None
                hold_on = config.ch_freeze[i] and hld is not None and hld_ok[i]
                multi = sum((bool(config.ch_live[i]), bool(config.ch_max_hold[i]),
                             bool(config.ch_min_hold[i]), hold_on, avg_on)) > 1
                if config.ch_live[i]:
                    l_col = CH_LIVE_DIM[i] if avg_on else CH_COLORS[i]
                    legend_items.append((f"{CH_NAMES[i]} LIVE" if multi else CH_NAMES[i], l_col, "solid"))
                if config.ch_max_hold[i]:
                    legend_items.append((f"{CH_NAMES[i]} MAX", CH_MAX_COLORS[i], "dash"))
                if hold_on:
                    legend_items.append((f"{CH_NAMES[i]} REF", CH_HOLD_COLORS[i], "dashdot"))
                if avg_on:
                    legend_items.append((f"{CH_NAMES[i]} AVG", CH_AVG_COLORS[i], "solid"))
                if config.ch_min_hold[i]:
                    legend_items.append((f"{CH_NAMES[i]} MIN", CH_MIN_COLORS[i], "dot"))

            # Render back-to-front per channel so Live, Avg, Ref, Min, and Max Hold compose cleanly!
            for i in reversed(enabled):
                avg_on = config.ch_avg_on[i] and config.avg_count > 1 and avg is not None
                hold_on = config.ch_freeze[i] and hld is not None and hld_ok[i]
                det = "max" if live[i].size > pw * 2 else "minmax"
                if config.ch_min_hold[i] and mn is not None:
                    _draw_trace(c, mn[i], bot_db, top_db, 0, 0, pw, spec_h,
                                CH_MIN_COLORS[i], width=1.2, axis_x=freq, detector="min", dash="dot")
                if hold_on:
                    _draw_trace(c, hld[i], bot_db, top_db, 0, 0, pw, spec_h,
                                CH_HOLD_COLORS[i], width=1.4, axis_x=freq, detector=det, dash="dashdot")
                if config.ch_live[i]:
                    l_col = CH_LIVE_DIM[i] if avg_on else CH_COLORS[i]
                    _draw_trace(c, live[i], bot_db, top_db, 0, 0, pw, spec_h,
                                l_col, width=1.5 if not avg_on else 1.2, axis_x=freq, detector=det)
                if avg_on:
                    _draw_trace(c, avg[i], bot_db, top_db, 0, 0, pw, spec_h,
                                CH_AVG_COLORS[i], width=2.0, axis_x=freq, detector=det)
                if config.ch_max_hold[i] and mx is not None:
                    _draw_trace(c, mx[i], bot_db, top_db, 0, 0, pw, spec_h,
                                CH_MAX_COLORS[i], width=1.4, axis_x=freq, detector="max", dash="dash")

            # Reserve top-left inline legend + top-right Nyquist badge so M1..M4 never collide with them
            _, nz, phys = effective_band(fs, config, passband)
            warn_txt = (f"FILTERED NZ{nz}" if phys else
                        (f"ASSUMED NZ{nz}" if nz > 1 else "FOLDED · ALIASES POSSIBLE"))
            ww, _ = measure_text(warn_txt, style="sans_bold", size=11)
            warn_rect = (PLOT_X + pw - ww - 20, PLOT_Y + 8, ww + 12, 22)
            leg_w = 20 + sum(19 + measure_text(lbl, style="sans_bold", size=11)[0] + 12 for lbl, _, _ in legend_items)
            avoid_boxes = [warn_rect, (PLOT_X + 10, PLOT_Y + 8, leg_w, 24)]

            # Collision-free peak diamonds M1..M4
            peak_boxes = []
            if config.peaks_on and meas and meas.get("peaks") and freq.size >= 2:
                f0, f1 = float(freq[0]), float(freq[-1])
                peak_boxes = place_peak_labels(
                    meas["peaks"], f0, f1 - f0, top_db, bot_db, PLOT_X, PLOT_Y, pw, spec_h,
                    avoid=avoid_boxes)
                for idx_p, (px, py, lx, ly, bw, bh, lbl) in enumerate(peak_boxes):
                    col = MKR_A_CLR if idx_p == 0 else ACCENT
                    _draw_diamond(c, px - PLOT_X, py - PLOT_Y, 5, col)

            # User Marker A & Delta Marker B
            if meas and freq.size >= 2:
                f0, f1 = float(freq[0]), float(freq[-1])
                fspan = max(f1 - f0, 1.0)
                for row_m, (tag, mk, col) in enumerate((("A", meas.get("marker_a"), MKR_A_CLR),
                                                        ("B", meas.get("marker_b"), MKR_B_CLR))):
                    if mk:
                        px = pw * (mk["freq_hz"] - f0) / fspan
                        py = spec_h * max(0.0, min(1.0, (top_db - mk["db"]) / max(top_db - bot_db, 1.0)))
                        _draw_dashed_v(c, px, 0, spec_h, col)
                        _draw_diamond(c, px, py, 6, col)
                        plot_texts.append((min(PLOT_X + pw - 122, PLOT_X + px + 7),
                                           PLOT_Y + 34 + row_m * 18,
                                           f"{tag}: {mk['freq_hz'] / 1e6:.3f}M", col, "mono_bold", 12, "left"))

            if config.cursors:
                for u, lbl in ((config.cx1, "X1"), (config.cx2, "X2")):
                    cx = pw * u
                    _draw_dashed_v(c, cx, 0, spec_h, CURSOR_CLR)
                    plot_texts.append((PLOT_X + cx + 4, PLOT_Y + spec_h - 18, lbl, CURSOR_CLR, "mono_bold", 11, "left"))
                for u, lbl in ((config.cy1, "Y1"), (config.cy2, "Y2")):
                    cy = spec_h * u
                    _draw_dashed_h(c, 0, cy, pw, CURSOR_CLR)
                    plot_texts.append((PLOT_X + 8, PLOT_Y + cy - 15, lbl, CURSOR_CLR, "mono_bold", 11, "left"))

            c.pixels_into(buf, PLOT_X, PLOT_Y, pw, PLOT_H)
            if snap.get("pl_dpx") is not None:
                _overlay_pl_density(buf, snap["pl_dpx"], PLOT_X, PLOT_Y, pw, spec_h)

            # Inline single-line trace legend (top-left of plot)
            _draw_plot_legend(buf, PLOT_X + 10, PLOT_Y + 8, legend_items)

            # Draw subtle peak callout pills over plot (zero collision!)
            for idx_p, (px, py, lx, ly, bw, bh, lbl) in enumerate(peak_boxes):
                col = MKR_A_CLR if idx_p == 0 else TEXT
                fill_rect(buf, lx, ly, bw, bh, 0x0A111C)
                _outline_rect(buf, lx, ly, bw, bh, MKR_A_CLR if idx_p == 0 else BORDER_HI)
                draw_text(buf, lx + 5, ly + 2, lbl, col, style="mono_bold", size=11, align="left")

            # Subtle Nyquist / aliasing status badge in top-right of plot
            bx, by, bw_w, bh_w = warn_rect
            fill_rect(buf, bx, by, bw_w, bh_w, 0x161B26)
            _outline_rect(buf, bx, by, bw_w, bh_w, 0x4A3A14)
            draw_text(buf, bx + 6, by + 4, warn_txt, WARN, style="sans_bold", size=11, align="left")

            # Native waterfall LUT blit strictly inside plot_rect
            if config.waterfall:
                _outline_rect(buf, PLOT_X, WF_Y, pw, WF_H, BORDER_HI)
                blit_waterfall(buf, snap["wf_buf"], snap["wf_rows"],
                               PLOT_X + 1, WF_Y + 1, pw - 2, WF_H - 2, bot_db, top_db)
                draw_text(buf, PLOT_X + 6, WF_Y - 17,
                          f"WATERFALL · {CH_NAMES[config.channel]} ({snap['wf_rows']} FRAMES)",
                          MUTED, style="sans_bold", size=11, align="left")

        elif config.view == "scope":
            samples = snap["scope_samples"]
            s_min = snap["scope_min"]
            s_max = snap["scope_max"]
            math_y = snap["scope_math"]
            _draw_graticule(c, 0, 0, pw, PLOT_H)

            trig_u = max(0.0, min(1.0, 0.5 + config.h_pos))
            _draw_dashed_v(c, pw * trig_u, 0, PLOT_H, 0x334861)

            enabled = [i for i in range(4) if config.channels[i]] or [config.channel]
            env_bands = []
            for i in reversed(enabled):
                g = config.ch_gains[i]
                off = config.ch_offsets[i]
                vdiv = 0.25 / g
                top = (GRID_VDIVS / 2 - off) * vdiv
                bot = (-GRID_VDIVS / 2 - off) * vdiv
                if config.envelope_mode and s_min is not None and s_max is not None:
                    # Native translucent envelope fill after pixels_into + crisp upper/lower edges
                    n_s = s_min[i].size
                    edges = np.linspace(0, n_s, pw + 1, dtype=int) if n_s > pw else None
                    if edges is not None:
                        vlo = np.minimum.reduceat(s_min[i], edges[:-1])
                        vhi = np.maximum.reduceat(s_max[i], edges[:-1])
                    else:
                        xp = np.linspace(0, n_s - 1, pw)
                        vlo = np.interp(xp, np.arange(n_s), s_min[i])
                        vhi = np.interp(xp, np.arange(n_s), s_max[i])
                    yt = np.rint(PLOT_Y + PLOT_H * np.clip((top - vhi) / (top - bot), 0.0, 1.0)).astype(np.int32)
                    yb = np.rint(PLOT_Y + PLOT_H * np.clip((top - vlo) / (top - bot), 0.0, 1.0)).astype(np.int32)
                    env_bands.append((yt, yb, CH_COLORS[i]))
                    _draw_trace(c, s_min[i], bot, top, 0, 0, pw, PLOT_H, CH_MIN_COLORS[i], width=1.1, dash="dot")
                    _draw_trace(c, s_max[i], bot, top, 0, 0, pw, PLOT_H, CH_MAX_COLORS[i], width=1.1, dash="dash")
                _draw_trace(c, samples[i], bot, top, 0, 0, pw, PLOT_H, CH_COLORS[i], width=1.9)

            if math_y is not None:
                ag = config.ch_gains[config.channel]
                vdiv = 0.25 / ag
                _draw_trace(c, math_y, -GRID_VDIVS / 2 * vdiv, GRID_VDIVS / 2 * vdiv,
                            0, 0, pw, PLOT_H, MATH_CLR, width=1.8)

            # Trigger level dashed line
            tg = config.ch_gains[config.trig_src]
            toff = config.ch_offsets[config.trig_src]
            tvdiv = 0.25 / tg
            ttop = (GRID_VDIVS / 2 - toff) * tvdiv
            tbot = (-GRID_VDIVS / 2 - toff) * tvdiv
            ty = PLOT_H * max(0.0, min(1.0, (ttop - config.level) / (ttop - tbot)))
            _draw_dashed_h(c, 0, ty, pw, WARN)

            if config.cursors:
                for u, lbl in ((config.cx1, "X1"), (config.cx2, "X2")):
                    cx = pw * u
                    _draw_dashed_v(c, cx, 0, PLOT_H, CURSOR_CLR)
                    plot_texts.append((PLOT_X + cx + 4, PLOT_Y + PLOT_H - 18, lbl, CURSOR_CLR, "mono_bold", 11, "left"))
                for u, lbl in ((config.cy1, "Y1"), (config.cy2, "Y2")):
                    cy = PLOT_H * u
                    _draw_dashed_h(c, 0, cy, pw, CURSOR_CLR)
                    plot_texts.append((PLOT_X + 8, PLOT_Y + cy - 15, lbl, CURSOR_CLR, "mono_bold", 11, "left"))

            c.pixels_into(buf, PLOT_X, PLOT_Y, pw, PLOT_H)
            if snap.get("pl_dpo") is not None:
                _overlay_pl_density(buf, snap["pl_dpo"], PLOT_X, PLOT_Y, pw, PLOT_H)
            for yt, yb, col in env_bands:
                fill_band(buf, PLOT_X, yt, yb, col, alpha32=6)

            # Compact inline trace legend (top-left of Scope plot)
            scope_leg = [(CH_NAMES[i], CH_COLORS[i], "solid") for i in enabled]
            if config.envelope_mode:
                scope_leg.append((f"{CH_NAMES[config.channel]} ENV", CH_MAX_COLORS[config.channel], "dash"))
            if math_y is not None:
                scope_leg.append((f"MATH ({config.math.upper()})", MATH_CLR, "solid"))
            _draw_plot_legend(buf, PLOT_X + 10, PLOT_Y + 8, scope_leg)

            if any(clip):
                fill_rect(buf, PLOT_X + pw - 110, PLOT_Y + 8, 100, 22, 0x381216)
                _outline_rect(buf, PLOT_X + pw - 110, PLOT_Y + 8, 100, 22, STOP_CLR)
                draw_text(buf, PLOT_X + pw - 60, PLOT_Y + 12, "ADC CLIPPED",
                          STOP_CLR, style="sans_bold", size=11, align="center")

        elif config.view == "xy":
            samples = snap["scope_samples"]
            xch, ych = config.xy_pair
            c.rect(0, 0, pw, PLOT_H, BG)
            side = min(pw, PLOT_H)
            ox = (pw - side) // 2
            _draw_graticule(c, ox, 0, side, side, hdivs=8, vdivs=8)
            gx = config.ch_gains[xch]
            gy = config.ch_gains[ych]
            xs = np.clip(samples[xch] * gx, -1.0, 1.0)
            ys = np.clip(samples[ych] * gy, -1.0, 1.0)
            step = max(1, xs.size // 4096)
            px = ox + side * (0.5 + 0.5 * xs[::step])
            py = side * (0.5 - 0.5 * ys[::step])
            c.path(px, py, CH_COLORS[xch], width=1.8)
            c.pixels_into(buf, PLOT_X, PLOT_Y, pw, PLOT_H)
            draw_text(buf, PLOT_X + ox - 12, PLOT_Y + side // 2 - 8,
                      f"Y: {CH_NAMES[ych]} ({config.ch_gains[ych]}x)",
                      CH_COLORS[ych], style="sans_bold", size=12, align="right")
            _draw_plot_legend(buf, PLOT_X + ox + 10, PLOT_Y + 8, [
                (f"X:{CH_NAMES[xch]}", CH_COLORS[xch], "solid"),
                (f"Y:{CH_NAMES[ych]}", CH_COLORS[ych], "solid"),
            ])

        else:  # network
            freq, s, _ = snap["network"]
            _draw_graticule(c, 0, 0, pw, PLOT_H)
            c.rect(0, PLOT_H // 2, pw, 2, MUTED)
            for i, (out, inp) in enumerate(((0, 0), (1, 0), (0, 1), (1, 1))):
                vals = s[:, out, inp]
                gain = 20 * np.log10(np.maximum(np.abs(vals), 1e-10))
                phase = np.angle(vals, deg=True)
                _draw_trace(c, gain, -70, 10, 0, 0, pw, PLOT_H // 2, CH_COLORS[i], width=1.8, axis_x=freq)
                j = np.flatnonzero(np.abs(np.diff(phase)) > 180) + 1
                x = pw * (freq - freq[0]) / max(float(freq[-1] - freq[0]), 1.0)
                c.path(np.insert(x, j, np.nan),
                       np.insert(PLOT_H * (0.75 - phase / 720.0), j, np.nan),
                       CH_COLORS[i], width=1.8)
            c.pixels_into(buf, PLOT_X, PLOT_Y, pw, PLOT_H)

        for x, y, text, rgb, style, size, align in plot_texts:
            draw_text(buf, x, y, text, rgb, style=style, size=size, align=align)

        # 3. Clean 2-row x 4-col Measurement Strip (uses ~4 Hz damped readout_measurements!)
        blit_rect(buf, self._chrome_buf, MEAS_X, MEAS_Y, mw, MEAS_H)
        ro_meas = snap.get("readout_measurements", meas)
        _draw_measurements(buf, config, ro_meas, cur_ro, snap["network"], clip, mw)

    def render(self, snap, *, views=None, hover_id=None, tx_enabled=False,
               tab=None, menu_open=True, dp_fps=None, dsp_fps=None, pinned_idx=-1):
        """Render or incrementally update into a free scene buffer, then atomically publish it.

        Returns `(scene_buf, chrome_gen, ui_gen, dyn_gen, layout_info)`.
        """
        config = snap["controls"]
        views = tuple(views or (["spectrum", "scope", "xy"] + (["network"] if snap["network"] else [])))
        active_tab = resolve_tab(config.view, tab)
        clip = tuple(snap["clipped"])
        net_bounds = (float(snap["network"][0][0]), float(snap["network"][0][-1])) if snap["network"] else None
        chrome_key = (config, views, snap["fs"], snap["passband"], clip, tx_enabled, active_tab, bool(menu_open), net_bounds)

        chrome_changed = chrome_key != self._chrome_key
        if chrome_changed:
            self._chrome_key = chrome_key
            self._build_chrome(config, views, snap["fs"], snap["passband"], clip, tx_enabled,
                               active_tab, menu_open, net_bounds=net_bounds)

        snap_key = (id(snap), snap["frame"], config.view, round(dp_fps or 0, 0), round(dsp_fps or 0, 0))
        front_buf = self._bufs[self._front]

        # Fast hover-only path: copy dynamic regions from front instead of re-rasterizing plot!
        hover_only = (not chrome_changed and self._buf_snap_key[self._front] == snap_key)
        if hover_only and self._buf_hover_id[self._front] == hover_id:
            return (front_buf, self._chrome_gen, self._ui_gen, self._dyn_gen,
                    self._layout_info(menu_open))

        # Pick a free buffer index not currently displayed (front) or pinned by the compositor
        back = next(i for i in range(3) if i != self._front and i != pinned_idx)
        back_buf = self._bufs[back]

        if self._buf_chrome_gen[back] != self._chrome_gen:
            blit_rect(back_buf, self._chrome_buf, 0, 0, SCREEN_W, SCREEN_H)
            self._buf_chrome_gen[back] = self._chrome_gen
            self._buf_hover_id[back] = None
            self._buf_snap_key[back] = None

        # Sync hover highlight on back buffer (at most 2 tiny button rects!)
        dirty_ui_rects = []
        old_h = self._buf_hover_id[back]
        if old_h != hover_id:
            if old_h is not None and old_h in self._key_by_id:
                r = self._key_by_id[old_h].rect
                blit_rect(back_buf, self._chrome_buf, *r)
                dirty_ui_rects.append(r)
            if hover_id is not None and hover_id in self._key_by_id:
                k = self._key_by_id[hover_id]
                _draw_softkey(back_buf, k, hovered=True)
                dirty_ui_rects.append(k.rect)
            self._buf_hover_id[back] = hover_id

        # Also record front's previous hover rect so compositor knows exact changed buttons
        front_h = self._buf_hover_id[self._front]
        if front_h != hover_id and not chrome_changed:
            changed = []
            if front_h is not None and front_h in self._key_by_id:
                changed.append(self._key_by_id[front_h].rect)
            if hover_id is not None and hover_id in self._key_by_id:
                changed.append(self._key_by_id[hover_id].rect)
            self._ui_gen += 1
            self._ui_dirty_log.append((self._ui_gen, tuple(changed)))
            if len(self._ui_dirty_log) > 12:
                self._ui_dirty_log = self._ui_dirty_log[-12:]

        if hover_only:
            if self._buf_snap_key[back] != snap_key:
                pw = plot_width(menu_open)
                mw = meas_width(menu_open)
                blit_rect(back_buf, front_buf, *TOP_DYN_RECT)
                blit_rect(back_buf, front_buf, PLOT_X, PLOT_Y, pw, PLOT_H)
                blit_rect(back_buf, front_buf, MEAS_X, MEAS_Y, mw, MEAS_H)
                self._buf_snap_key[back] = snap_key
            self.hover_only_renders += 1
        else:
            self._draw_dynamic(back_buf, snap, tx_enabled=tx_enabled, menu_open=menu_open,
                               dp_fps=dp_fps, dsp_fps=dsp_fps)
            self._buf_snap_key[back] = snap_key
            self._dyn_gen += 1
            self.dynamic_renders += 1

        self._front = back
        return (back_buf, self._chrome_gen, self._ui_gen, self._dyn_gen,
                self._layout_info(menu_open))

    def _layout_info(self, menu_open):
        return {
            "buf_idx": self._front,
            "top_dyn": TOP_DYN_RECT,
            "plot": (PLOT_X, PLOT_Y, plot_width(menu_open), PLOT_H),
            "meas": (MEAS_X, MEAS_Y, meas_width(menu_open), MEAS_H),
            "ui_log": tuple(self._ui_dirty_log),
            "menu_open": bool(menu_open),
        }


def _draw_measurements(buf, config, meas, cur_ro, network, clip, mw):
    cells = []
    if config.view == "spectrum" and meas:
        cells = [
            ("M1 PEAK FREQ", f"{meas['peak_freq_hz'] / 1e6:.3f} MHz", MKR_A_CLR),
            ("M1 LEVEL", f"{meas['peak_db']:.2f} dBFS", MKR_A_CLR),
            ("SFDR", f"{meas['sfdr_dbc']:.1f} dBc", TEXT),
            ("NOISE FLOOR", f"{meas['noise_floor_dbfs_hz']:.1f} dBFS/Hz", TEXT),
            ("CH POWER", f"{meas['channel_power_dbfs']:.2f} dBFS", TEXT),
            ("OBW 99%", fmt_freq(meas["obw_99_hz"]), TEXT),
        ]
        if meas.get("marker_delta"):
            d = meas["marker_delta"]
            cells.append(("MKR Δ(B−A)", f"{fmt_freq(d['df_hz'])} / {d['ddb']:+.1f} dB", MKR_B_CLR))
        elif meas.get("marker_a"):
            ma = meas["marker_a"]
            cells.append(("MARKER A", f"{ma['freq_hz'] / 1e6:.3f}M · {ma['db']:.1f} dB", MKR_A_CLR))
        else:
            cells.append(("RBW / WIN", f"{fmt_freq(meas['rbw_hz'])} · {config.window[:4].upper()}", MUTED))
        if cur_ro:
            cells.append(("CUR Δf / ΔdB", f"{fmt_freq(cur_ro['dx'])} · {cur_ro['dy']:+.1f} dB", CURSOR_CLR))
        else:
            cells.append(("REF / SCALE", f"{config.ref_db:+.0f} dBFS · {config.db_div} dB/div", MUTED))

    elif config.view in ("scope", "xy") and meas:
        cells = [
            ("Vpp", f"{meas['vpp']:.4f} FS", CH_COLORS[config.channel]),
            ("Vrms", f"{meas['vrms']:.4f} FS", TEXT),
            ("FREQUENCY", fmt_freq(meas["freq_hz"]), ACCENT),
            ("PERIOD", fmt_time(meas["period_s"]), TEXT),
            ("Vmin / Vmax", f"{meas['vmin']:+.3f} / {meas['vmax']:+.3f}", TEXT),
            ("DUTY / RISE", (f"{meas['duty_pct']:.1f}% · {fmt_time(meas['rise_s'])}"
                             if meas["duty_pct"] is not None else "--"), TEXT),
            ("SINAD / ENOB", (f"{meas['snr_db']:.1f} dB · {meas['enob']:.2f}b"
                              if meas["snr_db"] is not None else "--"), RUN_CLR),
        ]
        if cur_ro:
            cells.append(("CUR Δt / ΔV", f"{fmt_time(cur_ro['dx'])} · {cur_ro['dy']:+.3f}", CURSOR_CLR))
        else:
            cells.append(("Vmean (DC)", f"{meas['vmean']:+.4f} FS", MUTED))

    elif config.view == "network" and network:
        freq, s, _ = network
        for i, (out, inp) in enumerate(((0, 0), (1, 0), (0, 1), (1, 1))):
            vals = s[:, out, inp]
            mag = 20 * np.log10(np.maximum(np.abs(vals), 1e-10))
            k = int(mag.argmax())
            ph = float(np.angle(vals[k], deg=True))
            cells.append((f"S{out + 1}{inp + 1} PEAK", f"{mag[k]:.2f} dB @ {freq[k] / 1e6:.1f}M", CH_COLORS[i]))
            cells.append((f"S{out + 1}{inp + 1} PHASE", f"{ph:+.1f}°", MUTED))

    cols = 4
    cw = mw // cols
    for idx, (lbl, val, clr) in enumerate(cells[:8]):
        row = idx // cols
        col = idx % cols
        x = MEAS_X + 14 + col * cw
        y = MEAS_Y + 9 + row * 54
        draw_text(buf, x, y, lbl, DIM, style="sans_bold", size=10, align="left")
        draw_text(buf, x, y + 17, val, clr, style="mono_bold", size=15, align="left")


# Shared standalone renderer for one-shot render_snapshot / render callers
_LEGACY_RENDERER = None


def render_snapshot(c, snap, *, views=None, pointer=None, hover_id=None, tx_enabled=False,
                    tab=None, menu_open=True, dp_fps=None, dsp_fps=None):
    """Render one complete 1920x1080 RGB565 DisplayPort frame (backward-compatible API)."""
    global _LEGACY_RENDERER
    if _LEGACY_RENDERER is None:
        _LEGACY_RENDERER = SceneRenderer()
    buf, *_ = _LEGACY_RENDERER.render(
        snap, views=views, hover_id=hover_id, tx_enabled=tx_enabled,
        tab=tab, menu_open=menu_open, dp_fps=dp_fps, dsp_fps=dsp_fps)
    out = buf.copy()
    if pointer is not None:
        draw_cursor(out, pointer[0], pointer[1])
    return out


def render(c, config, raw, fs, network, source, count, passband=None):
    from measure import (
        TraceHistory, clipped, compute_math, cursor_readout,
        scope_measurements, spectrum, spectrum_measurements, window,
    )
    hist = TraceHistory()
    snap = {
        "controls": config, "source": source, "frame": count, "fs": fs,
        "passband": passband, "network": network, "trig_status": "FREE",
        "clipped": [False] * 4, "measurements": None, "cursors_readout": None,
        "spec_freq": None, "spec_live": None, "spec_avg": None, "spec_max": None,
        "spec_min": None, "wf_buf": None, "wf_rows": 0,
        "scope_samples": None, "scope_min": None, "scope_max": None, "scope_math": None,
    }
    if config.view != "network" and raw is not None:
        snap["clipped"] = [bool(x) for x in clipped(raw)]
        if config.view == "spectrum":
            freq, live = spectrum(raw, fs, config, passband)
            avg, mx, mn, _ = hist.update_spectrum(
                (config.fft_size, config.window, config.left, config.right, config.nz, passband),
                live, config.avg_count, config.channel, freeze=config.ch_freeze)
            snap.update(spec_freq=freq, spec_live=live, spec_avg=avg, spec_max=mx, spec_min=mn,
                        spec_hold=hist.spec_hold, spec_hold_valid=tuple(hist._spec_hold_set),
                        wf_buf=hist.wf_buf, wf_rows=hist.wf_rows,
                        measurements=spectrum_measurements(freq, live[config.channel], fs,
                                                           min(raw.shape[1], config.fft_size),
                                                           config.window, config.marker_a, config.marker_b),
                        cursors_readout=cursor_readout(config, fs, freq))
        else:
            samples, st, _ = window(raw, config)
            avg, mn, mx = hist.update_scope((config.span, config.h_pos), samples, config.avg_count)
            snap.update(trig_status=st, scope_samples=avg, scope_min=mn, scope_max=mx,
                        scope_math=compute_math(avg, config.math),
                        measurements=scope_measurements(avg[config.channel], fs),
                        cursors_readout=cursor_readout(config, fs))
    return render_snapshot(c, snap)
