# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
"""Host command-stream encoder & driver for the FPGA PL 1080p60 display renderer (`sscope_display_pl`).

Translates live instrument snapshots (`Bench` / `PlCapture` / `Demo`) and interactive UI state
into compact 32-bit AXI-Stream scene packets for `disp_dma` MM2S -> `sscope_display_pl` ->
`disp_datamover` S2MM -> ZynqMP PS `S_AXI_HP2_FPD` DDR4 DRM PRIME framebuffers.

Zero ARM pixel rendering, zero 4 MiB framebuffer cache flushes, and zero ARM waterfall scrolling!
"""

from __future__ import annotations

import numpy as np

from canvas_sw import rgb565
from measure import GRID_HDIVS, GRID_VDIVS, effective_band, envelope
import panel

# Screen & hardware grid geometry (exact match with `rtl/core/sscope_display_pl.v`)
SCREEN_W = 1920
SCREEN_H = 1080
HUD_COLS = 240
HUD_ROWS = 68
HUD_CELLS = HUD_COLS * HUD_ROWS
MAX_TRACE_COLS = 1536
SCOPE_COLS = 512
WF_COLS = 384
WF_WORDS_PER_ROW = WF_COLS // 4  # 96 u32
WF_Y_TOP = 634
WF_INNER_Y = 640

# View modes & density plane formats
VIEW_SPECTRUM = 0
VIEW_SCOPE = 1
VIEW_XY = 2
VIEW_VNA = 3

DENS_DPX_256X128 = 0
DENS_DPO_512X128 = 1
DENS_XY_256X256 = 2

# Secondary trace styles
SEC_STYLE_SOLID = 0
SEC_STYLE_DASH = 1
SEC_STYLE_DOT = 2
SEC_STYLE_DASHDOT = 3
SEC_STYLE_ENVELOPE = 4

# Command opcodes
OP_FRAME_HDR = 0x01
OP_HUD_CLEAR = 0x02
OP_HUD_SPAN = 0x03
OP_TRACE_PRI = 0x04
OP_TRACE_SEC = 0x05
OP_DENSITY = 0x06
OP_WF_CLEAR = 0x07
OP_WF_PUSH = 0x08
OP_RENDER = 0x09

HDR_MAGIC_HI = 0x5344  # "SD"
DONE_MAGIC_HI = 0x4450  # "DP"

# Foreground palette indices (`UI_FG_PAL` in `sscope_display_pl`)
FG_TEXT = 0
FG_MUTED = 1
FG_DIM = 2
FG_ACCENT = 3
FG_WARN = 4
FG_RUN = 5
FG_STOP = 6
FG_CH = (7, 8, 9, 10)
FG_CH_MAX = (11, 12, 13, 14)
FG_CH_AVG = (15, 16, 17, 18)
FG_CH_HOLD = (19, 20, 21, 22)
FG_CH_MIN = (23, 24, 25, 26)
FG_MATH = 27
FG_CURSOR = 28
FG_MKR_A = 29
FG_WHITE = 30
FG_DARK = 31

# Background surface palette indices (`UI_BG_PAL` in `sscope_display_pl`)
BG_TRANSPARENT = 0
BG_BG = 1
BG_BAR = 2
BG_BAR_WELL = 3
BG_RAIL = 4
BG_CARD = 5
BG_CARD_SEL = 6
BG_BTN = 7
BG_BTN_ON = 8
BG_BTN_HOVER = 9
BG_RUN = 10
BG_STOP = 11
BG_WARN = 12
BG_PILL = 13
BG_TOGGLE_ON = 14
BG_INV_BADGE = 15

# Border / accent palette indices (`UI_BDR_PAL` in `sscope_display_pl`)
BDR_BORDER = 0
BDR_HI = 1
BDR_ACCENT = 2
BDR_WARN = 3
BDR_RUN = 4
BDR_STOP = 5
BDR_CH = (6, 7, 8, 9)
BDR_MATH = 10
BDR_MKR_A = 11
BDR_WARN_MUTED = 12
BDR_SUBTLE = 13
BDR_MUTED = 14
BDR_CH1_MAX = 15

# Border mask bits
BDR_TOP = 1
BDR_BOT = 2
BDR_LEFT = 4
BDR_RIGHT = 8

# Special benchtop glyphs mapped to slots 1..=22 in hardware `DISPLAY_FONT_8X16` ROM
_GLYPH_MAP = {
    "Δ": 1,
    "μ": 2,
    "±": 3,
    "Ω": 4,
    "°": 5,
    "×": 6,
    "·": 7,
    "●": 8,
    "■": 9,
    "▲": 10,
    "▼": 11,
    "◀": 12,
    "▶": 13,
    "▸": 14,
    "◂": 15,
    "−": 16,
    "│": 17,
    "─": 18,
    "┄": 19,
    "┈": 20,
    "━": 21,
    "▪": 22,
    "β": ord("b"),
    "–": ord("-"),
    "—": ord("-"),
}

_RGB_TO_FG = {
    panel.TEXT: FG_TEXT,
    panel.MUTED: FG_MUTED,
    panel.DIM: FG_DIM,
    panel.ACCENT: FG_ACCENT,
    panel.WARN: FG_WARN,
    panel.RUN_CLR: FG_RUN,
    panel.STOP_CLR: FG_STOP,
    panel.MATH_CLR: FG_MATH,
    panel.CURSOR_CLR: FG_CURSOR,
    panel.MKR_A_CLR: FG_MKR_A,
    panel.CH_COLORS[0]: FG_CH[0],
    panel.CH_COLORS[1]: FG_CH[1],
    panel.CH_COLORS[2]: FG_CH[2],
    panel.CH_COLORS[3]: FG_CH[3],
    panel.CH_MAX_COLORS[0]: FG_CH_MAX[0],
    panel.CH_MAX_COLORS[1]: FG_CH_MAX[1],
    panel.CH_MAX_COLORS[2]: FG_CH_MAX[2],
    panel.CH_MAX_COLORS[3]: FG_CH_MAX[3],
    panel.CH_AVG_COLORS[0]: FG_CH_AVG[0],
    panel.CH_AVG_COLORS[1]: FG_CH_AVG[1],
    panel.CH_AVG_COLORS[2]: FG_CH_AVG[2],
    panel.CH_AVG_COLORS[3]: FG_CH_AVG[3],
    panel.CH_HOLD_COLORS[0]: FG_CH_HOLD[0],
    panel.CH_HOLD_COLORS[1]: FG_CH_HOLD[1],
    panel.CH_HOLD_COLORS[2]: FG_CH_HOLD[2],
    panel.CH_HOLD_COLORS[3]: FG_CH_HOLD[3],
    panel.CH_MIN_COLORS[0]: FG_CH_MIN[0],
    panel.CH_MIN_COLORS[1]: FG_CH_MIN[1],
    panel.CH_MIN_COLORS[2]: FG_CH_MIN[2],
    panel.CH_MIN_COLORS[3]: FG_CH_MIN[3],
}

_RGB_TO_BDR = {
    panel.BORDER: BDR_BORDER,
    panel.BORDER_HI: BDR_HI,
    panel.ACCENT: BDR_ACCENT,
    panel.WARN: BDR_WARN,
    panel.RUN_CLR: BDR_RUN,
    panel.STOP_CLR: BDR_STOP,
    panel.MATH_CLR: BDR_MATH,
    panel.MKR_A_CLR: BDR_MKR_A,
    panel.MUTED: BDR_MUTED,
    panel.CH_COLORS[0]: BDR_CH[0],
    panel.CH_COLORS[1]: BDR_CH[1],
    panel.CH_COLORS[2]: BDR_CH[2],
    panel.CH_COLORS[3]: BDR_CH[3],
    panel.CH_MAX_COLORS[0]: BDR_CH1_MAX,
}


def encode_char(ch: str) -> int:
    """Map Unicode character to 7-bit hardware `DISPLAY_FONT_8X16` glyph index."""
    if ch in _GLYPH_MAP:
        return _GLYPH_MAP[ch]
    o = ord(ch)
    if 32 <= o <= 126:
        return o
    return 32


def pack_hud_cell(
    glyph: int = 32,
    *,
    fg: int = FG_TEXT,
    bg: int = BG_TRANSPARENT,
    bdr_mask: int = 0,
    bdr_clr: int = BDR_BORDER,
    accent_mode: int = 0,
    bold: bool = False,
) -> int:
    """Pack one 32-bit `hud_grid` cell word matching `sscope_display_pl`."""
    return (
        (int(glyph) & 0x7F)
        | ((int(fg) & 0x1F) << 7)
        | ((int(bg) & 0x0F) << 12)
        | ((int(bdr_mask) & 0x0F) << 16)
        | ((int(bdr_clr) & 0x0F) << 20)
        | ((int(accent_mode) & 0x03) << 24)
        | ((1 if bold else 0) << 26)
    )


def _fg_idx(rgb: int) -> int:
    return _RGB_TO_FG.get(rgb, FG_TEXT)


def _bdr_idx(rgb: int) -> int:
    return _RGB_TO_BDR.get(rgb, BDR_ACCENT)


def _hud_fill_box(
    grid: np.ndarray,
    c0: int,
    r0: int,
    cw: int,
    rh: int,
    *,
    bg: int,
    bdr_clr: int | None = None,
    top_accent: int | None = None,
    bot_accent: int | None = None,
) -> None:
    """Fill a rectangular box of 8x16 cells in `grid` with optional 1px outline & accent bars."""
    c1 = min(HUD_COLS, c0 + cw)
    r1 = min(HUD_ROWS, r0 + rh)
    c0 = max(0, c0)
    r0 = max(0, r0)
    if c0 >= c1 or r0 >= r1:
        return
    base = np.uint32(pack_hud_cell(32, fg=FG_TEXT, bg=bg))
    grid[r0:r1, c0:c1] = base
    if bdr_clr is not None:
        bc = (bdr_clr & 0x0F) << 20
        bdr_clr_mask = np.uint32(0xFFFF_FFFF ^ (0xF << 20))
        # Set top/bottom/left/right 1px border flags cleanly on box perimeter
        grid[r0, c0:c1] = (grid[r0, c0:c1] & bdr_clr_mask) | np.uint32((BDR_TOP << 16) | bc)
        grid[r1 - 1, c0:c1] = (grid[r1 - 1, c0:c1] & bdr_clr_mask) | np.uint32((BDR_BOT << 16) | bc)
        grid[r0:r1, c0] = (grid[r0:r1, c0] & bdr_clr_mask) | np.uint32((BDR_LEFT << 16) | bc)
        grid[r0:r1, c1 - 1] = (grid[r0:r1, c1 - 1] & bdr_clr_mask) | np.uint32((BDR_RIGHT << 16) | bc)
    accent_mask = np.uint32(0xFFFF_FFFF ^ ((0xF << 20) | (3 << 24)))
    if top_accent is not None:
        ac = (top_accent & 0x0F) << 20
        grid[r0, c0:c1] = (grid[r0, c0:c1] & accent_mask) | np.uint32((1 << 24) | ac)
    if bot_accent is not None:
        ac = (bot_accent & 0x0F) << 20
        grid[r1 - 1, c0:c1] = (grid[r1 - 1, c0:c1] & accent_mask) | np.uint32((2 << 24) | ac)


def _hud_put_text(
    grid: np.ndarray,
    col: int,
    row: int,
    text: str,
    fg: int,
    *,
    bg: int | None = None,
    bold: bool = False,
    align: str = "left",
    max_cols: int | None = None,
) -> None:
    """Stamp crisp 8x16 text into `grid` preserving existing cell backgrounds & borders."""
    if not (0 <= row < HUD_ROWS) or not text:
        return
    s = str(text)
    if max_cols is not None and len(s) > max_cols:
        s = s[:max_cols]
    n = len(s)
    if align == "center":
        c0 = col - (n // 2)
    elif align == "right":
        c0 = col - n
    else:
        c0 = col
    fg_bits = (fg & 0x1F) << 7
    bold_bit = (1 << 26) if bold else 0
    for i, ch in enumerate(s):
        c = c0 + i
        if 0 <= c < HUD_COLS:
            cur = int(grid[row, c])
            use_bg = ((cur >> 12) & 0x0F) if bg is None else (bg & 0x0F)
            keep_bdr = cur & ((0xF << 16) | (0xF << 20) | (0x3 << 24))
            grid[row, c] = np.uint32(
                encode_char(ch) | fg_bits | (use_bg << 12) | keep_bdr | bold_bit
            )


def _pack_trace_cols(
    vals: np.ndarray,
    low: float,
    high: float,
    plot_h: int,
    n_out: int,
    *,
    axis_x: np.ndarray | None = None,
    detector: str = "minmax",
    y_offset: int = 0,
    pane_h: int | None = None,
    break_mask: np.ndarray | None = None,
) -> np.ndarray:
    """Map 1D float trace into `n_out` packed `u32` `{dy_hi[10:0] << 11 | dy_lo[10:0]}` columns.

    Connects consecutive columns vertically so narrowband peaks and steep Scope edges render as
    crisp continuous lines with zero gaps. Non-finite or masked samples emit `2047` (hidden break).
    """
    ph = int(plot_h if pane_h is None else pane_h)
    span = max(float(high) - float(low), 1e-12)
    if vals is None or vals.size < 2:
        return np.full(n_out, 2047, dtype=np.uint32)

    if axis_x is None and vals.size == n_out:
        v_lo = vals.astype(np.float32, copy=False)
        v_hi = v_lo
    elif axis_x is None and vals.size > n_out:
        edges = np.linspace(0, vals.size, n_out + 1, dtype=np.int32)
        if detector == "max":
            v_hi = np.maximum.reduceat(vals, edges[:-1])
            v_lo = v_hi
        elif detector == "min":
            v_lo = np.minimum.reduceat(vals, edges[:-1])
            v_hi = v_lo
        else:
            v_lo = np.minimum.reduceat(vals, edges[:-1])
            v_hi = np.maximum.reduceat(vals, edges[:-1])
    else:
        if axis_x is not None:
            x_src = axis_x.astype(np.float64, copy=False)
            x_dst = np.linspace(float(x_src[0]), float(x_src[-1]), n_out, dtype=np.float64)
            v_interp = np.interp(x_dst, x_src, vals.astype(np.float64, copy=False))
            v_lo = v_hi = v_interp.astype(np.float32)
        else:
            x_dst = np.linspace(0.0, float(vals.size - 1), n_out, dtype=np.float64)
            v_interp = np.interp(x_dst, np.arange(vals.size, dtype=np.float64), vals.astype(np.float64))
            v_lo = v_hi = v_interp.astype(np.float32)

    # Convert to plot-relative Y (higher value -> smaller dy)
    y_top = np.rint(y_offset + (ph - 1) * np.clip((high - v_hi) / span, 0.0, 1.0)).astype(np.int32)
    y_bot = np.rint(y_offset + (ph - 1) * np.clip((high - v_lo) / span, 0.0, 1.0)).astype(np.int32)

    # Connect consecutive columns vertically (unless broken by NaN or phase wrap)
    bad = ~(np.isfinite(v_lo) & np.isfinite(v_hi))
    if break_mask is not None and break_mask.size == n_out:
        bad = bad | break_mask

    prev_mid = np.empty_like(y_top)
    prev_mid[0] = y_top[0]
    prev_mid[1:] = (y_top[:-1] + y_bot[:-1]) >> 1
    conn_ok = ~bad
    conn_ok[1:] &= ~bad[:-1]
    conn_ok[0] = False

    dy_lo = np.where(conn_ok, np.minimum(y_top, prev_mid), y_top)
    dy_hi = np.where(conn_ok, np.maximum(y_bot, prev_mid), y_bot)
    dy_lo = np.clip(dy_lo, 0, 1022).astype(np.uint32)
    dy_hi = np.clip(dy_hi, 0, 1022).astype(np.uint32)
    packed = dy_lo | (dy_hi << 11)
    if np.any(bad):
        packed[bad] = np.uint32(2047 | (2047 << 11))
    return packed


def _pack_envelope_cols(
    v_min: np.ndarray,
    v_max: np.ndarray,
    low: float,
    high: float,
    plot_h: int,
    n_out: int,
) -> np.ndarray:
    """Pack Scope min/max envelope bounds `[dy_lo..dy_hi]` into `n_out` u32 words."""
    span = max(float(high) - float(low), 1e-12)
    if v_min is None or v_max is None or v_min.size < 2:
        return np.full(n_out, 2047, dtype=np.uint32)
    if v_min.size > n_out:
        edges = np.linspace(0, v_min.size, n_out + 1, dtype=np.int32)
        lo_v = np.minimum.reduceat(v_min, edges[:-1])
        hi_v = np.maximum.reduceat(v_max, edges[:-1])
    elif v_min.size == n_out:
        lo_v, hi_v = v_min, v_max
    else:
        xp = np.linspace(0.0, float(v_min.size - 1), n_out)
        idx = np.arange(v_min.size, dtype=np.float64)
        lo_v = np.interp(xp, idx, v_min)
        hi_v = np.interp(xp, idx, v_max)
    dy_lo = np.clip(np.rint((plot_h - 1) * np.clip((high - hi_v) / span, 0.0, 1.0)), 0, 1022).astype(np.uint32)
    dy_hi = np.clip(np.rint((plot_h - 1) * np.clip((high - lo_v) / span, 0.0, 1.0)), 0, 1022).astype(np.uint32)
    return np.minimum(dy_lo, dy_hi) | (np.maximum(dy_lo, dy_hi) << 11)


def _xy_density_256x256(x_sig: np.ndarray, y_sig: np.ndarray, gx: float, gy: float) -> np.ndarray:
    """Accumulate crisp 256x256 uint8 phosphor density plane for XY Lissajous mode."""
    plane = np.zeros((256, 256), dtype=np.uint8)
    if x_sig is None or y_sig is None or x_sig.size < 2:
        return plane
    step = max(1, x_sig.size // 4096)
    xs = np.clip(x_sig[::step] * gx, -1.0, 1.0)
    ys = np.clip(y_sig[::step] * gy, -1.0, 1.0)
    ix = np.clip(np.rint(127.5 + 125.0 * xs).astype(np.int32), 1, 254)
    iy = np.clip(np.rint(127.5 - 125.0 * ys).astype(np.int32), 1, 254)
    # 2x2 soft phosphor kernel for crisp glowing Lissajous curves
    acc = np.zeros((256, 256), dtype=np.uint16)
    np.add.at(acc, (ix, iy), 16)
    np.add.at(acc, (ix + 1, iy), 8)
    np.add.at(acc, (ix, iy + 1), 8)
    plane[:] = np.minimum(acc, 63).astype(np.uint8)
    return plane


class PlDisplayEncoder:
    """Stateful incremental command-stream encoder for `sscope_display_pl`."""

    def __init__(self):
        self._hud_shadow = np.zeros((HUD_ROWS, HUD_COLS), dtype=np.uint32)
        self._hud_synced = False
        self._seq = 0
        self._wf_last_frame = -1
        self._wf_last_key = None

    def reset_state(self):
        """Force full HUD + waterfall resynchronization on next frame."""
        self._hud_synced = False
        self._wf_last_frame = -1
        self._wf_last_key = None

    def _build_hud_grid(
        self,
        snap: dict,
        *,
        views,
        hover_id,
        tx_enabled: bool,
        tab,
        menu_open: bool,
        dp_fps,
        dsp_fps,
        peak_boxes,
        legend_items,
    ) -> np.ndarray:
        """Build complete `68 x 240` HUD panel & text cell grid from `panel.py` layout."""
        grid = np.zeros((HUD_ROWS, HUD_COLS), dtype=np.uint32)
        config = snap["controls"]
        source = snap["source"]
        count = snap["frame"]
        fs = snap["fs"]
        passband = snap["passband"]
        trig_status = snap["trig_status"]
        clip = tuple(snap["clipped"])
        meas = snap["measurements"]
        ro_meas = snap.get("readout_measurements", meas)
        cur_ro = snap["cursors_readout"]
        active_tab = panel.resolve_tab(config.view, tab)

        # --- TIER 1: Top Instrument Application Bar (rows 0..2, y = 0..47) ---
        _hud_fill_box(grid, 0, 0, HUD_COLS, 3, bg=BG_BAR)
        grid[2, :] |= np.uint32((BDR_BOT << 16) | (BDR_BORDER << 20))
        _hud_put_text(grid, 6, 1, "sScope", FG_TEXT, bold=True)
        _hud_put_text(grid, 16, 1, "│", FG_DIM)

        # RX ONLY / TX ARMED badge (cols 58..67)
        rx_bg = BG_RUN if not tx_enabled else BG_WARN
        rx_fg = FG_RUN if not tx_enabled else FG_WARN
        rx_bdr = BDR_RUN if not tx_enabled else BDR_WARN
        _hud_fill_box(grid, 58, 1, 10, 1, bg=rx_bg, bdr_clr=rx_bdr)
        _hud_put_text(grid, 63, 1, "RX ONLY" if not tx_enabled else "TX ARMED", rx_fg, bold=True, align="center")

        # Source badge (cols 69..82)
        src_fg = FG_WARN if source == "DEMO" else FG_ACCENT
        _hud_fill_box(grid, 69, 1, 14, 1, bg=BG_CARD, bdr_clr=BDR_HI)
        _hud_put_text(grid, 76, 1, source[:12], src_fg, bold=True, align="center")

        # Mode telemetry summary (cols 84..155)
        if config.view == "spectrum" and fs:
            (lo, hi), _, _ = effective_band(fs, config, passband)
            f0 = lo + (hi - lo) * config.left
            f1 = lo + (hi - lo) * config.right
            rbw_s = panel.fmt_freq(meas["rbw_hz"]) if meas else "--"
            telem = f"{fs / 1e9:g} GS/s │ CF {(f0 + f1) / 2e6:.1f} MHz │ SPAN {(f1 - f0) / 1e6:.1f} MHz │ RBW {rbw_s}"
        elif config.view == "scope" and fs:
            tb_s = panel.fmt_time(config.span / (fs * GRID_HDIVS)) + "/div"
            telem = f"{fs / 1e9:g} GS/s │ {tb_s} │ {config.span} pts │ {panel.CH_NAMES[config.trig_src]} {config.edge.upper()} {config.level:+.2f}"
        elif config.view == "xy" and fs:
            xch, ych = config.xy_pair
            telem = f"{fs / 1e9:g} GS/s │ XY {panel.CH_NAMES[xch]} vs {panel.CH_NAMES[ych]} │ {config.span} pts"
        else:
            mode = snap["network"][2].upper() if snap["network"] else "VNA"
            npts = len(snap["network"][0]) if snap["network"] else 0
            telem = f"TWO-PORT VNA │ {mode} │ 50 Ω │ {npts} PTS"
        _hud_put_text(grid, 84, 1, telem, FG_TEXT, max_cols=71)

        # Trigger / status pill (cols 156..165)
        running = config.run_mode == "run" and not config.hold
        if trig_status in ("TRIG", "LIVE") and running:
            st_bg, st_fg, st_bdr = BG_RUN, FG_RUN, BDR_RUN
        elif trig_status in ("AUTO", "WAIT") or config.run_mode == "single":
            st_bg, st_fg, st_bdr = BG_WARN, FG_WARN, BDR_WARN
        else:
            st_bg, st_fg, st_bdr = BG_STOP, FG_STOP, BDR_STOP
        _hud_fill_box(grid, 156, 1, 10, 1, bg=st_bg, bdr_clr=st_bdr)
        st_lbl = "T'D" if trig_status == "TRIG" else ("STOP" if not running else trig_status)
        _hud_put_text(grid, 161, 1, st_lbl[:8], st_fg, bold=True, align="center")

        # Performance readout (cols 167..181)
        if dp_fps is not None or dsp_fps is not None:
            fps_s = f"{(dp_fps or 0):2.0f}dp {(dsp_fps or 0):2.0f}dsp"
        else:
            fps_s = f"PL #{count:05d}"
        _hud_put_text(grid, 181, 1, fps_s, FG_MUTED, align="right")

        # --- TIER 2: Bottom Channel Dock & Measurement Card (rows 59..67, y = 944..1079) ---
        _hud_fill_box(grid, 0, 59, HUD_COLS, HUD_ROWS - 59, bg=BG_BAR)
        grid[59, :] |= np.uint32((BDR_TOP << 16) | (BDR_BORDER << 20))

        meas_c0 = 78
        meas_cw = 125 if menu_open else 160
        _hud_fill_box(grid, meas_c0, 60, meas_cw, 7, bg=BG_CARD, bdr_clr=BDR_BORDER)
        col_step = meas_cw // 4
        for col in range(1, 4):
            grid[61:66, meas_c0 + col * col_step] |= np.uint32((BDR_LEFT << 16) | (BDR_BORDER << 20))
        grid[63, meas_c0 + 1 : meas_c0 + meas_cw - 1] |= np.uint32((BDR_TOP << 16) | (BDR_SUBTLE << 20))

        # Populate 2x4 measurement cells
        cells = self._measurement_cells(config, ro_meas, cur_ro, snap["network"])
        for idx, (lbl, val, fg_c) in enumerate(cells[:8]):
            row_i = idx // 4
            col_i = idx % 4
            cx = meas_c0 + 2 + col_i * col_step
            ry = 60 + row_i * 3
            _hud_put_text(grid, cx, ry, lbl, FG_DIM, bold=True, max_cols=col_step - 3)
            _hud_put_text(grid, cx, ry + 1, val, fg_c, bold=True, max_cols=col_step - 3)

        # --- TIER 3: Right Contextual Inspector Sidebar (cols 205..239, rows 3..67) ---
        if menu_open:
            _hud_fill_box(grid, 205, 3, HUD_COLS - 205, HUD_ROWS - 3, bg=BG_RAIL)
            grid[3:HUD_ROWS, 205] |= np.uint32((BDR_LEFT << 16) | (BDR_BORDER << 20))
            sections, _ = panel._inspector_sections(config, active_tab, fs=fs, passband=passband)
            for sy, title in sections:
                sr = max(6, min(61, sy // 16))
                _hud_put_text(grid, 207, sr, title, FG_DIM, bold=True, max_cols=32)
            if config.view == "network":
                _hud_put_text(grid, 207, 8, "TWO-PORT VNA MODE", FG_ACCENT, bold=True)
                _hud_put_text(grid, 207, 10, "50 Ω Reference Impedance", FG_MUTED)
                _hud_put_text(grid, 207, 12, "Top: Magnitude (dB)", FG_MUTED)
                _hud_put_text(grid, 207, 14, "Bottom: Phase (deg)", FG_MUTED)
            grid[62, 207:238] |= np.uint32((BDR_TOP << 16) | (BDR_BORDER << 20))
            _hud_put_text(grid, 207, 63, "Space Run · S Single · V Mode", FG_DIM, max_cols=32)
            _hud_put_text(grid, 207, 64, "1-4 Ch · M/N Hold · A Avg · W WF", FG_DIM, max_cols=32)
            _hud_put_text(grid, 207, 65, "Tab Panel · H Menu · Wheel Zoom", FG_DIM, max_cols=32)

        # --- Stamp ALL Interactive 3-Tier Softkeys (exact coordinates from `panel.softkeys`) ---
        keys = panel.softkeys(config, views, passband, tab=active_tab, menu_open=menu_open, fs=fs, clipped_flags=clip)
        for k in keys:
            self._stamp_softkey(grid, k, hovered=(k.id == hover_id))

        # --- Plot Axis Ticks, Margin Badges, Inline Legend, Peak Callouts & Warning Badge ---
        pw = 1536 if menu_open else 1816
        self._stamp_plot_annotations(
            grid, snap, menu_open=menu_open, pw=pw, peak_boxes=peak_boxes, legend_items=legend_items
        )
        return grid

    @staticmethod
    def _stamp_softkey(grid: np.ndarray, k: panel.Softkey, *, hovered: bool) -> None:
        c0 = max(0, min(HUD_COLS - 1, k.x // 8))
        cw = max(2, (k.x + k.w + 3) // 8 - c0)
        acc_fg = _fg_idx(k.accent)
        acc_bdr = _bdr_idx(k.accent)

        if k.kind == "mode":
            bg = BG_BTN_ON if k.active else (BG_BTN_HOVER if hovered else BG_BAR_WELL)
            _hud_fill_box(
                grid, c0, 1, cw, 1, bg=bg,
                bdr_clr=(BDR_HI if hovered else BDR_BORDER),
                bot_accent=(acc_bdr if k.active else None),
            )
            _hud_put_text(grid, c0 + cw // 2, 1, k.label, FG_TEXT if k.active else FG_MUTED,
                          bold=k.active, align="center", max_cols=cw)
            return

        if k.kind == "acq":
            if k.id == "acq:runstop":
                bg = BG_RUN if k.active else BG_STOP
                _hud_fill_box(grid, c0, 1, cw, 1, bg=bg, bdr_clr=acc_bdr)
                _hud_put_text(grid, c0 + cw // 2, 1, k.label, acc_fg, bold=True, align="center", max_cols=cw)
                return
            bg = BG_WARN if k.active else (BG_BTN_HOVER if hovered else BG_BTN)
            bdr = acc_bdr if k.active else (BDR_HI if hovered else BDR_BORDER)
            _hud_fill_box(grid, c0, 1, cw, 1, bg=bg, bdr_clr=bdr)
            _hud_put_text(grid, c0 + cw // 2, 1, k.label, acc_fg if k.active else FG_TEXT,
                          bold=True, align="center", max_cols=cw)
            return

        if k.kind == "menu":
            bg = BG_BTN_HOVER if hovered else (BG_CARD_SEL if k.active else BG_BTN)
            _hud_fill_box(grid, c0, 1, cw, 1, bg=bg, bdr_clr=(BDR_ACCENT if hovered else BDR_BORDER))
            _hud_put_text(grid, c0 + cw // 2, 1, k.label, FG_TEXT if k.active else FG_MUTED,
                          bold=True, align="center", max_cols=cw)
            return

        if k.kind == "card":
            bg = BG_CARD_SEL if (k.selected or hovered) else BG_CARD
            bdr = acc_bdr if k.selected else (BDR_HI if hovered else BDR_BORDER)
            top_bar = acc_bdr if k.active else BDR_HI
            _hud_fill_box(grid, c0, 60, cw, 7, bg=bg, bdr_clr=bdr, top_accent=top_bar)
            _hud_put_text(grid, c0 + 1, 61, k.label, acc_fg if k.active else FG_MUTED, bold=True, max_cols=cw - 3)
            if k.active and k.selected:
                _hud_put_text(grid, c0 + cw - 2, 61, "▪", acc_fg)
            _hud_put_text(grid, c0 + 1, 63, k.value, FG_TEXT if k.active else FG_DIM, bold=True, max_cols=cw - 2)
            sub_fg = FG_STOP if "CLIP" in k.sub else (FG_WARN if "TRIG" in k.sub else FG_MUTED)
            _hud_put_text(grid, c0 + 1, 65, k.sub, sub_fg, max_cols=cw - 2)
            return

        if k.kind == "tab":
            bg = BG_CARD_SEL if k.active else (BG_BTN_HOVER if hovered else BG_RAIL)
            _hud_fill_box(grid, c0, 4, cw, 2, bg=bg, bot_accent=(acc_bdr if k.active else BDR_BORDER))
            _hud_put_text(grid, c0 + cw // 2, 4, k.label, FG_TEXT if k.active else FG_MUTED,
                          bold=k.active, align="center", max_cols=cw)
            return

        r0 = max(6, min(61, k.y // 16))
        rh = max(2, (k.h + 8) // 16)
        if k.kind == "toggle":
            bg = BG_CARD_SEL if k.active else (BG_BTN_HOVER if hovered else BG_CARD)
            bdr = acc_bdr if k.active else (BDR_HI if hovered else BDR_BORDER)
            _hud_fill_box(grid, c0, r0, cw, rh, bg=bg, bdr_clr=bdr)
            _hud_put_text(grid, c0 + 1, r0, k.label, FG_TEXT if k.active else FG_MUTED,
                          bold=k.active, max_cols=max(1, cw - 7))
            # Right status pill
            pw_c = 5
            px_c = c0 + cw - pw_c - 1
            _hud_fill_box(grid, px_c, r0, pw_c, 1, bg=(BG_TOGGLE_ON if k.active else BG_BAR_WELL),
                          bdr_clr=(acc_bdr if k.active else BDR_BORDER))
            _hud_put_text(grid, px_c + pw_c // 2, r0, k.value[:4], acc_fg if k.active else FG_DIM,
                          bold=True, align="center")
            return

        if k.kind == "step_btn":
            bg = BG_BTN_HOVER if hovered else BG_BTN
            _hud_fill_box(grid, c0, r0, cw, rh, bg=bg, bdr_clr=(acc_bdr if hovered else BDR_HI))
            _hud_put_text(grid, c0 + cw // 2, r0, k.label, FG_TEXT, bold=True, align="center")
            return

        if k.kind == "step_val":
            bg = BG_CARD_SEL if k.active else (BG_BTN_HOVER if hovered else BG_BAR_WELL)
            _hud_fill_box(grid, c0, r0, cw, rh, bg=bg, bdr_clr=(acc_bdr if (k.active or hovered) else BDR_BORDER))
            _hud_put_text(grid, c0 + cw // 2, r0, k.label, acc_fg if k.active else FG_TEXT,
                          bold=True, align="center", max_cols=cw - 1)
            return

        if k.kind == "seg":
            if k.disabled:
                bg, fg, bdr = BG_BAR_WELL, (acc_fg if k.active else FG_DIM), (acc_bdr if k.active else BDR_BORDER)
            else:
                bg = BG_BTN_ON if k.active else (BG_BTN_HOVER if hovered else BG_BTN)
                fg = acc_fg if k.active else (FG_TEXT if hovered else FG_MUTED)
                bdr = acc_bdr if k.active else (BDR_HI if hovered else BDR_BORDER)
            _hud_fill_box(grid, c0, r0, cw, rh, bg=bg, bdr_clr=bdr, bot_accent=(acc_bdr if k.active else None))
            _hud_put_text(grid, c0 + cw // 2, r0, k.label, fg, bold=k.active, align="center", max_cols=cw)
            return

        # Default action button
        bg = BG_BTN_ON if k.active else (BG_BTN_HOVER if hovered else BG_BTN)
        _hud_fill_box(grid, c0, r0, cw, rh, bg=bg, bdr_clr=(acc_bdr if (k.active or hovered) else BDR_HI))
        _hud_put_text(grid, c0 + cw // 2, r0, k.label, acc_fg if k.active else FG_TEXT,
                      bold=True, align="center", max_cols=cw - 1)

    @staticmethod
    def _measurement_cells(config, meas, cur_ro, network):
        cells = []
        if config.view == "spectrum" and meas:
            cells = [
                ("M1 PEAK FREQ", f"{meas['peak_freq_hz'] / 1e6:.3f} MHz", FG_MKR_A),
                ("M1 LEVEL", f"{meas['peak_db']:.2f} dBFS", FG_MKR_A),
                ("SFDR", f"{meas['sfdr_dbc']:.1f} dBc", FG_TEXT),
                ("NOISE FLOOR", f"{meas['noise_floor_dbfs_hz']:.1f} dBFS/Hz", FG_TEXT),
                ("CH POWER", f"{meas['channel_power_dbfs']:.2f} dBFS", FG_TEXT),
                ("OBW 99%", panel.fmt_freq(meas["obw_99_hz"]), FG_TEXT),
            ]
            if meas.get("marker_delta"):
                d = meas["marker_delta"]
                cells.append(("MKR Δ(B−A)", f"{panel.fmt_freq(d['df_hz'])} / {d['ddb']:+.1f} dB", FG_ACCENT))
            elif meas.get("marker_a"):
                ma = meas["marker_a"]
                cells.append(("MARKER A", f"{ma['freq_hz'] / 1e6:.3f}M · {ma['db']:.1f} dB", FG_MKR_A))
            else:
                cells.append(("RBW / WIN", f"{panel.fmt_freq(meas['rbw_hz'])} · {config.window[:4].upper()}", FG_MUTED))
            if cur_ro:
                cells.append(("CUR Δf / ΔdB", f"{panel.fmt_freq(cur_ro['dx'])} · {cur_ro['dy']:+.1f} dB", FG_CURSOR))
            else:
                cells.append(("REF / SCALE", f"{config.ref_db:+.0f} dBFS · {config.db_div} dB/div", FG_MUTED))
        elif config.view in ("scope", "xy") and meas:
            cells = [
                ("Vpp", f"{meas['vpp']:.4f} FS", FG_CH[config.channel]),
                ("Vrms", f"{meas['vrms']:.4f} FS", FG_TEXT),
                ("FREQUENCY", panel.fmt_freq(meas["freq_hz"]), FG_ACCENT),
                ("PERIOD", panel.fmt_time(meas["period_s"]), FG_TEXT),
                ("Vmin / Vmax", f"{meas['vmin']:+.3f} / {meas['vmax']:+.3f}", FG_TEXT),
                ("DUTY / RISE", (f"{meas['duty_pct']:.1f}% · {panel.fmt_time(meas['rise_s'])}"
                                 if meas["duty_pct"] is not None else "--"), FG_TEXT),
                ("SINAD / ENOB", (f"{meas['snr_db']:.1f} dB · {meas['enob']:.2f}b"
                                  if meas["snr_db"] is not None else "--"), FG_RUN),
            ]
            if cur_ro:
                cells.append(("CUR Δt / ΔV", f"{panel.fmt_time(cur_ro['dx'])} · {cur_ro['dy']:+.3f}", FG_CURSOR))
            else:
                cells.append(("Vmean (DC)", f"{meas['vmean']:+.4f} FS", FG_MUTED))
        elif config.view == "network" and network:
            freq, s, _ = network
            for i, (out_p, in_p) in enumerate(((0, 0), (1, 0), (0, 1), (1, 1))):
                vals = s[:, out_p, in_p]
                mag = 20.0 * np.log10(np.maximum(np.abs(vals), 1e-10))
                k = int(mag.argmax())
                ph = float(np.angle(vals[k], deg=True))
                cells.append((f"S{out_p + 1}{in_p + 1} PEAK", f"{mag[k]:.2f} dB @ {freq[k] / 1e6:.1f}M", FG_CH[i]))
                cells.append((f"S{out_p + 1}{in_p + 1} PHASE", f"{ph:+.1f}°", FG_MUTED))
        return cells

    @staticmethod
    def _stamp_plot_annotations(grid, snap, *, menu_open: bool, pw: int, peak_boxes, legend_items):
        config = snap["controls"]
        fs = snap["fs"]
        passband = snap["passband"]
        clip = snap["clipped"]
        px0 = panel.PLOT_X
        py0 = panel.PLOT_Y
        p_c0 = (px0 + 4) // 8
        p_c1 = (px0 + pw) // 8

        # Inline plot trace legend pill (top-left of plot, row 5)
        if legend_items:
            parts = []
            for lbl, fg_c, sw in legend_items:
                parts.append((sw, lbl, fg_c))
            total_len = 2 + sum(len(lbl) + 4 for _, lbl, _ in parts)
            lc0 = (p_c0 + 2) if config.view != "xy" else ((428 if menu_open else 568) // 8 + 2)
            _hud_fill_box(grid, lc0, 5, total_len, 1, bg=BG_PILL, bdr_clr=BDR_HI)
            cx = lc0 + 1
            for sw, lbl, fg_c in parts:
                _hud_put_text(grid, cx, 5, f"{sw} {lbl}", fg_c, bold=True)
                cx += len(lbl) + 4

        if config.view == "spectrum" and fs:
            top_db = config.ref_db
            spec_h = panel.SPEC_WF_H if config.waterfall else panel.PLOT_H
            _hud_put_text(grid, 2, 3, "dBFS", FG_MUTED, bold=True)
            for k in range(GRID_VDIVS + 1):
                gy = py0 + spec_h * k // GRID_VDIVS
                val = top_db - k * config.db_div
                _hud_put_text(grid, 8, max(4, min(56, (gy - 6) // 16)), f"{val:.0f}", FG_MUTED, align="right")

            (lo, hi), nz, phys = effective_band(fs, config, passband)
            f0_m = (lo + (hi - lo) * config.left) / 1e6
            f1_m = (lo + (hi - lo) * config.right) / 1e6
            for k in range(0, GRID_HDIVS + 1, 2):
                gx = px0 + pw * k // GRID_HDIVS
                fv = f0_m + (f1_m - f0_m) * k / GRID_HDIVS
                al = "right" if (k == GRID_HDIVS and not menu_open) else "center"
                _hud_put_text(grid, gx // 8, 57, f"{fv:.2f}", FG_MUTED, align=al)
            axis_lbl = (
                f"{'FILTERED RF' if phys else ('ASSUMED NZ' + str(nz) if nz > 1 else 'FOLDED')} MHz   "
                f"CF {(f0_m + f1_m) / 2:.2f} MHz   SPAN {f1_m - f0_m:.2f} MHz"
            )
            _hud_put_text(grid, (px0 + pw // 2) // 8, 58, axis_lbl, FG_DIM, bold=True, align="center")

            # Nyquist / aliasing badge (top-right inside plot, row 5)
            warn_txt = (
                f"FILTERED NZ{nz}" if phys else
                (f"ASSUMED NZ{nz}" if nz > 1 else "FOLDED · ALIASES POSSIBLE")
            )
            wlen = len(warn_txt) + 2
            wc0 = p_c1 - wlen - 1
            _hud_fill_box(grid, wc0, 5, wlen, 1, bg=BG_WARN, bdr_clr=BDR_WARN_MUTED)
            _hud_put_text(grid, wc0 + 1, 5, warn_txt, FG_WARN, bold=True)

            # Collision-free peak callout pills (M1..M4)
            for idx_p, (_, _, lx, ly, bw, _, lbl) in enumerate(peak_boxes):
                pc = max(p_c0 + 1, min(p_c1 - len(lbl) - 3, lx // 8))
                pr = max(6, min((py0 + spec_h) // 16 - 1, ly // 16))
                _hud_fill_box(grid, pc, pr, len(lbl) + 2, 1, bg=BG_PILL,
                              bdr_clr=(BDR_MKR_A if idx_p == 0 else BDR_HI))
                _hud_put_text(grid, pc + 1, pr, lbl, FG_MKR_A if idx_p == 0 else FG_TEXT, bold=True)

            if config.waterfall:
                _hud_put_text(
                    grid, p_c0, 39,
                    f"WATERFALL · {panel.CH_NAMES[config.channel]} ({min(64, max(1, snap['wf_rows']))} ROWS PL-BRAM)",
                    FG_MUTED, bold=True,
                )

        elif config.view == "scope" and fs:
            ag = config.ch_gains[config.channel]
            ao = config.ch_offsets[config.channel]
            vdiv = 0.25 / ag
            top = (GRID_VDIVS / 2 - ao) * vdiv
            _hud_put_text(grid, 2, 3, "FS", FG_CH[config.channel], bold=True)
            for k in range(GRID_VDIVS + 1):
                gy = py0 + panel.PLOT_H * k // GRID_VDIVS
                val = top - k * vdiv
                _hud_put_text(grid, 6, max(4, min(56, (gy - 6) // 16)), f"{val:+.2f}",
                              FG_CH[config.channel], align="right")
            # Left-edge inverted ground badges (1▸..4▸)
            enabled = [i for i in range(4) if config.channels[i]] or [config.channel]
            for i in reversed(enabled):
                g = config.ch_gains[i]
                off = config.ch_offsets[i]
                vd = 0.25 / g
                t_i = (GRID_VDIVS / 2 - off) * vd
                b_i = (-GRID_VDIVS / 2 - off) * vd
                gy = int(round(py0 + panel.PLOT_H * max(0.0, min(1.0, (t_i - 0.0) / (t_i - b_i)))))
                _hud_put_text(grid, 7, max(4, min(56, gy // 16)), f"{i + 1}▸",
                              FG_CH[i], bg=BG_INV_BADGE, bold=True)

            # Top trigger H-pos badge & right trigger level badge
            trig_u = max(0.0, min(1.0, 0.5 + config.h_pos))
            tx_c = max(p_c0, min(p_c1 - 2, int(round(px0 + pw * trig_u)) // 8 - 1))
            _hud_put_text(grid, tx_c, 3, "▼T", FG_WARN, bg=BG_INV_BADGE, bold=True)

            tg = config.ch_gains[config.trig_src]
            toff = config.ch_offsets[config.trig_src]
            tvd = 0.25 / tg
            ttop = (GRID_VDIVS / 2 - toff) * tvd
            tbot = (-GRID_VDIVS / 2 - toff) * tvd
            ty = int(round(py0 + panel.PLOT_H * max(0.0, min(1.0, (ttop - config.level) / (ttop - tbot)))))
            _hud_put_text(grid, p_c1 + 1, max(4, min(56, ty // 16)), "◂T", FG_WARN, bg=BG_INV_BADGE, bold=True)

            trig_off = int(round(config.span * trig_u))
            t0_ns = -trig_off * 1e9 / fs
            t1_ns = (config.span - 1 - trig_off) * 1e9 / fs
            for k in range(0, GRID_HDIVS + 1, 2):
                gx = px0 + pw * k // GRID_HDIVS
                tv = t0_ns + (t1_ns - t0_ns) * k / GRID_HDIVS
                al = "right" if (k == GRID_HDIVS and not menu_open) else "center"
                _hud_put_text(grid, gx // 8, 57, f"{tv:+.1f} ns", FG_MUTED, align=al)
            tb_s = panel.fmt_time(config.span / (fs * GRID_HDIVS)) + "/div"
            _hud_put_text(
                grid, (px0 + pw // 2) // 8, 58,
                f"TIMEBASE {tb_s}   H-POS {config.h_pos:+.2f}   TRIG {panel.CH_NAMES[config.trig_src]} {config.edge.upper()} {config.level:+.3f} FS",
                FG_DIM, bold=True, align="center",
            )
            if any(clip):
                _hud_fill_box(grid, p_c1 - 14, 5, 13, 1, bg=BG_STOP, bdr_clr=BDR_STOP)
                _hud_put_text(grid, p_c1 - 8, 5, "ADC CLIPPED", FG_STOP, bold=True, align="center")

        elif config.view == "xy":
            xch, ych = config.xy_pair
            ox = 428 if menu_open else 568
            _hud_put_text(
                grid, (ox + 416) // 8, 57,
                f"X-AXIS: {panel.CH_NAMES[xch]} ({panel.ADC_NAMES[xch]}) · {config.ch_gains[xch]}x",
                FG_CH[xch], bold=True, align="center",
            )
            _hud_put_text(
                grid, max(2, ox // 8 - 1), 30,
                f"Y:{panel.CH_NAMES[ych]} ({config.ch_gains[ych]}x)",
                FG_CH[ych], bold=True, align="right",
            )

        elif config.view == "network":
            _hud_put_text(grid, 2, 3, "dB/°", FG_MUTED, bold=True)
            for k, lbl in ((0, "+10"), (1, "-10"), (2, "-30"), (3, "-50"), (4, "-70/180"),
                           (5, "+90"), (6, "0°"), (7, "-90"), (8, "-180")):
                gy = py0 + panel.PLOT_H * k // 8
                _hud_put_text(grid, 8, max(4, min(56, (gy - 6) // 16)), lbl, FG_MUTED, align="right")
            if snap["network"] is not None:
                freq = snap["network"][0]
                f0, f1 = float(freq[0]), float(freq[-1])
                for k in range(0, GRID_HDIVS + 1, 2):
                    gx = px0 + pw * k // GRID_HDIVS
                    fv = (f0 + (f1 - f0) * k / GRID_HDIVS) / 1e6
                    _hud_put_text(grid, gx // 8, 57, f"{fv:.1f} MHz", FG_MUTED, align="center")
                _hud_put_text(
                    grid, (px0 + pw // 2) // 8, 58,
                    f"TWO-PORT S-PARAMETERS  ·  START {f0 / 1e6:.2f} MHz  ·  STOP {f1 / 1e6:.2f} MHz",
                    FG_DIM, bold=True, align="center",
                )

        if config.cursors and config.view in ("spectrum", "scope"):
            ph = panel.SPEC_WF_H if (config.view == "spectrum" and config.waterfall) else panel.PLOT_H
            cx1 = int(round(px0 + pw * config.cx1)) // 8
            cx2 = int(round(px0 + pw * config.cx2)) // 8
            cy1 = max(5, min(55, int(round(py0 + ph * config.cy1)) // 16 - 1))
            cy2 = max(5, min(55, int(round(py0 + ph * config.cy2)) // 16 - 1))
            bot_r = max(6, min(55, (py0 + ph) // 16 - 1))
            _hud_put_text(grid, cx1 + 1, bot_r, "X1", FG_CURSOR, bold=True)
            _hud_put_text(grid, cx2 + 1, bot_r, "X2", FG_CURSOR, bold=True)
            _hud_put_text(grid, p_c0 + 1, cy1, "Y1", FG_CURSOR, bold=True)
            _hud_put_text(grid, p_c0 + 1, cy2, "Y2", FG_CURSOR, bold=True)

    def _emit_hud_diff(self, out: list[np.ndarray], new_grid: np.ndarray) -> None:
        flat_new = new_grid.reshape(-1)
        if not self._hud_synced:
            out.append(np.array([OP_HUD_CLEAR, 0], dtype=np.uint32))
            diff = flat_new != 0
            self._hud_synced = True
        else:
            diff = flat_new != self._hud_shadow.reshape(-1)

        if np.any(diff):
            # Coalesce changed cells (bridge small gaps <= 2 cells to minimize span headers)
            idx = np.flatnonzero(diff)
            run_start = int(idx[0])
            run_end = run_start + 1
            spans: list[tuple[int, int]] = []
            for pos in idx[1:]:
                p = int(pos)
                if p <= run_end + 2:
                    run_end = p + 1
                else:
                    spans.append((run_start, run_end))
                    run_start = p
                    run_end = p + 1
            spans.append((run_start, run_end))

            for s0, s1 in spans:
                cnt = s1 - s0
                hdr = np.array([OP_HUD_SPAN, (s0 & 0xFFFF) | ((cnt & 0xFFFF) << 16)], dtype=np.uint32)
                out.append(hdr)
                out.append(np.ascontiguousarray(flat_new[s0:s1], dtype=np.uint32))

        self._hud_shadow[:] = new_grid

    def encode_frame(
        self,
        snap: dict,
        *,
        fb_phys_addr: int,
        views=None,
        pointer=None,
        hover_id=None,
        tx_enabled: bool = False,
        tab=None,
        menu_open: bool = True,
        dp_fps=None,
        dsp_fps=None,
        push_waterfall: bool | None = None,
        clear_waterfall: bool = False,
    ) -> np.ndarray:
        """Encode one complete 1080p frame into a flat `uint32` command stream for `sscope_display_pl`."""
        addr = int(fb_phys_addr)
        if addr < 0x0100_0000 or (addr & 0xFFF) != 0:
            raise ValueError(f"fb_phys_addr must be >= 16 MiB and 4 KiB-aligned, got 0x{addr:x}")

        config = snap["controls"]
        views = tuple(views or (["spectrum", "scope", "xy"] + (["network"] if snap["network"] else [])))
        self._seq = (self._seq + 1) & 0xFF

        view_map = {"spectrum": VIEW_SPECTRUM, "scope": VIEW_SCOPE, "xy": VIEW_XY, "network": VIEW_VNA}
        view_mode = view_map.get(config.view, VIEW_SPECTRUM)
        wf_on = bool(config.waterfall and view_mode == VIEW_SPECTRUM)

        if view_mode == VIEW_XY:
            plot_x = 428 if menu_open else 568
            plot_y = panel.PLOT_Y
            plot_w = 832
            plot_h = 832
        else:
            plot_x = panel.PLOT_X
            plot_y = panel.PLOT_Y
            plot_w = 1536 if menu_open else 1816
            plot_h = panel.SPEC_WF_H if wf_on else panel.PLOT_H

        pri_mask = 0
        sec_mask = 0
        pri_thick = 0
        sec_styles = 0
        pri_colors = [rgb565(c) for c in panel.CH_COLORS]
        sec_colors = [rgb565(c) for c in panel.CH_MAX_COLORS]
        trace_cmds: list[np.ndarray] = []
        dens_cmd: np.ndarray | None = None
        dens_en = False
        dens_kind = DENS_DPX_256X128
        dens_cmap = 0
        scope_512 = False
        peaks_mask = 0
        pk_xy = [(0, 0)] * 4
        mkr_a_on = False
        mkr_b_on = False
        mkr_a_xy = (0, 0)
        mkr_b_xy = (0, 0)
        trig_on = False
        trig_xy = (plot_x + plot_w // 2, plot_y + plot_h // 2)
        peak_boxes = []
        legend_items = []
        chunks: list[np.ndarray] = []

        # --- Per-mode trace, density & marker encoding ---
        if view_mode == VIEW_SPECTRUM:
            freq = snap["spec_freq"]
            live = snap["spec_live"]
            avg = snap["spec_avg"]
            mx = snap["spec_max"]
            mn = snap["spec_min"]
            hld = snap.get("spec_hold")
            hld_ok = snap.get("spec_hold_valid", (False, False, False, False))
            top_db = config.ref_db
            bot_db = config.spec_bottom_db
            enabled = [i for i in range(4) if config.channels[i]] or [config.channel]

            for i in enabled:
                avg_on = bool(config.ch_avg_on[i] and config.avg_count > 1 and avg is not None)
                hold_on = bool(config.ch_freeze[i] and hld is not None and hld_ok[i])
                multi = sum((bool(config.ch_live[i]), bool(config.ch_max_hold[i]),
                             bool(config.ch_min_hold[i]), hold_on, avg_on)) > 1

                # Primary layer: Avg (thick) if enabled, else Live
                if avg_on:
                    pri_data = avg[i]
                    pri_colors[i] = rgb565(panel.CH_AVG_COLORS[i])
                    pri_thick |= 1 << i
                    legend_items.append((f"{panel.CH_NAMES[i]} AVG", FG_CH_AVG[i], "━"))
                elif config.ch_live[i] and live is not None:
                    pri_data = live[i]
                    pri_colors[i] = rgb565(panel.CH_COLORS[i])
                    legend_items.append((f"{panel.CH_NAMES[i]} LIVE" if multi else panel.CH_NAMES[i], FG_CH[i], "─"))
                else:
                    pri_data = None

                if pri_data is not None:
                    cols = _pack_trace_cols(pri_data, bot_db, top_db, plot_h, MAX_TRACE_COLS,
                                            axis_x=freq, detector="max")
                    trace_cmds.append(np.array([OP_TRACE_PRI | (i << 8) | (MAX_TRACE_COLS << 16)], dtype=np.uint32))
                    trace_cmds.append(cols)
                    pri_mask |= 1 << i

                # Secondary layer: Max Hold > Frozen Ref > Min Hold > Dim Live (under Avg)
                sec_data = None
                sec_st = SEC_STYLE_DASH
                if config.ch_max_hold[i] and mx is not None:
                    sec_data = mx[i]
                    sec_colors[i] = rgb565(panel.CH_MAX_COLORS[i])
                    sec_st = SEC_STYLE_DASH
                    legend_items.append((f"{panel.CH_NAMES[i]} MAX", FG_CH_MAX[i], "┄"))
                elif hold_on:
                    sec_data = hld[i]
                    sec_colors[i] = rgb565(panel.CH_HOLD_COLORS[i])
                    sec_st = SEC_STYLE_DASHDOT
                    legend_items.append((f"{panel.CH_NAMES[i]} REF", FG_CH_HOLD[i], "┄"))
                elif config.ch_min_hold[i] and mn is not None:
                    sec_data = mn[i]
                    sec_colors[i] = rgb565(panel.CH_MIN_COLORS[i])
                    sec_st = SEC_STYLE_DOT
                    legend_items.append((f"{panel.CH_NAMES[i]} MIN", FG_CH_MIN[i], "┈"))
                elif avg_on and config.ch_live[i] and live is not None:
                    sec_data = live[i]
                    sec_colors[i] = rgb565(panel.CH_LIVE_DIM[i])
                    sec_st = SEC_STYLE_SOLID
                    legend_items.append((f"{panel.CH_NAMES[i]} LIVE", FG_CH[i], "─"))

                if sec_data is not None:
                    det = "min" if sec_st == SEC_STYLE_DOT else "max"
                    cols = _pack_trace_cols(sec_data, bot_db, top_db, plot_h, MAX_TRACE_COLS,
                                            axis_x=freq, detector=det)
                    trace_cmds.append(np.array([OP_TRACE_SEC | (i << 8) | (MAX_TRACE_COLS << 16)], dtype=np.uint32))
                    trace_cmds.append(cols)
                    sec_mask |= 1 << i
                    sec_styles |= (sec_st & 0xF) << (4 * i)

            # Hardware 256x128 DPX density plane (raw copy with zero repacking!)
            dpx = snap.get("pl_dpx")
            if dpx is not None and dpx.shape == (256, 128) and np.any(dpx):
                dens_en = True
                dens_kind = DENS_DPX_256X128
                dens_cmap = 0
                raw_w = np.ascontiguousarray(dpx, dtype=np.uint8).reshape(-1).view(np.uint32)
                dens_cmd = np.concatenate([
                    np.array([OP_DENSITY | (DENS_DPX_256X128 << 8) | (raw_w.size << 16)], dtype=np.uint32),
                    raw_w,
                ])

            # Peak diamonds & collision-free callout boxes (M1..M4)
            meas = snap.get("measurements")
            if config.peaks_on and meas and meas.get("peaks") and freq is not None and freq.size >= 2:
                f0, f1 = float(freq[0]), float(freq[-1])
                avoid = [
                    (plot_x + 10, plot_y + 8, 340, 26),
                    (plot_x + plot_w - 240, plot_y + 8, 232, 26),
                ]
                peak_boxes = panel.place_peak_labels(
                    meas["peaks"], f0, f1 - f0, top_db, bot_db, plot_x, plot_y, plot_w, plot_h, avoid=avoid
                )
                for idx_p, (px, py, *_rest) in enumerate(peak_boxes[:4]):
                    pk_xy[idx_p] = (int(round(px)), int(round(py)))
                    peaks_mask |= 1 << idx_p

            # User Markers A & B
            if meas and freq is not None and freq.size >= 2:
                f0, f1 = float(freq[0]), float(freq[-1])
                fspan = max(f1 - f0, 1.0)
                db_span = max(top_db - bot_db, 1.0)
                if meas.get("marker_a"):
                    ma = meas["marker_a"]
                    mkr_a_on = True
                    mkr_a_xy = (
                        int(round(plot_x + plot_w * (ma["freq_hz"] - f0) / fspan)),
                        int(round(plot_y + plot_h * max(0.0, min(1.0, (top_db - ma["db"]) / db_span)))),
                    )
                if meas.get("marker_b"):
                    mb = meas["marker_b"]
                    mkr_b_on = True
                    mkr_b_xy = (
                        int(round(plot_x + plot_w * (mb["freq_hz"] - f0) / fspan)),
                        int(round(plot_y + plot_h * max(0.0, min(1.0, (top_db - mb["db"]) / db_span)))),
                    )

            # Hardware circular 64-row waterfall push / clear
            wf_key = (config.channel, config.left, config.right, config.nz, config.ref_db, config.db_div)
            if clear_waterfall or (wf_on and self._wf_last_key is not None and self._wf_last_key != wf_key):
                chunks.append(np.array([OP_WF_CLEAR], dtype=np.uint32))
                self._wf_last_frame = -1
            self._wf_last_key = wf_key
            do_push = (wf_on and snap.get("wf_row") is not None and snap["frame"] != self._wf_last_frame) if push_waterfall is None else bool(push_waterfall)
            if do_push and snap.get("wf_row") is not None:
                wf_row = snap["wf_row"]
                span_db = max(top_db - bot_db, 1.0)
                if wf_row.size > WF_COLS:
                    edges = np.linspace(0, wf_row.size, WF_COLS + 1, dtype=np.int32)
                    red = np.maximum.reduceat(wf_row, edges[:-1])
                else:
                    xp = np.linspace(0.0, float(wf_row.size - 1), WF_COLS)
                    red = np.interp(xp, np.arange(wf_row.size, dtype=np.float64), wf_row)
                q = np.clip((red - bot_db) * (255.0 / span_db), 0.0, 255.0).astype(np.uint8)
                chunks.append(np.array([OP_WF_PUSH], dtype=np.uint32))
                chunks.append(np.ascontiguousarray(q).view(np.uint32))
                self._wf_last_frame = snap["frame"]

        elif view_mode == VIEW_SCOPE:
            scope_512 = True
            samples = snap["scope_samples"]
            s_min = snap["scope_min"]
            s_max = snap["scope_max"]
            math_y = snap["scope_math"]
            enabled = [i for i in range(4) if config.channels[i]] or [config.channel]

            for i in enabled:
                g = config.ch_gains[i]
                off = config.ch_offsets[i]
                vdiv = 0.25 / g
                top = (GRID_VDIVS / 2 - off) * vdiv
                bot = (-GRID_VDIVS / 2 - off) * vdiv
                if samples is not None:
                    cols = _pack_trace_cols(samples[i], bot, top, plot_h, SCOPE_COLS, detector="minmax")
                    trace_cmds.append(np.array([OP_TRACE_PRI | (i << 8) | (SCOPE_COLS << 16)], dtype=np.uint32))
                    trace_cmds.append(cols)
                    pri_mask |= 1 << i
                    pri_thick |= 1 << i
                    legend_items.append((panel.CH_NAMES[i], FG_CH[i], "━"))
                if config.envelope_mode and s_min is not None and s_max is not None:
                    ecols = _pack_envelope_cols(s_min[i], s_max[i], bot, top, plot_h, SCOPE_COLS)
                    trace_cmds.append(np.array([OP_TRACE_SEC | (i << 8) | (SCOPE_COLS << 16)], dtype=np.uint32))
                    trace_cmds.append(ecols)
                    sec_colors[i] = rgb565(panel.CH_COLORS[i])
                    sec_mask |= 1 << i
                    sec_styles |= (SEC_STYLE_ENVELOPE & 0xF) << (4 * i)
                    if i == config.channel:
                        legend_items.append((f"{panel.CH_NAMES[i]} ENV", FG_CH_MAX[i], "┄"))

            # Optional Math trace in an unused channel slot
            if math_y is not None:
                free_slots = [i for i in range(4) if not (pri_mask & (1 << i))]
                slot = free_slots[-1] if free_slots else 3
                ag = config.ch_gains[config.channel]
                vdiv = 0.25 / ag
                cols = _pack_trace_cols(math_y, -GRID_VDIVS / 2 * vdiv, GRID_VDIVS / 2 * vdiv,
                                        plot_h, SCOPE_COLS, detector="minmax")
                trace_cmds.append(np.array([OP_TRACE_PRI | (slot << 8) | (SCOPE_COLS << 16)], dtype=np.uint32))
                trace_cmds.append(cols)
                pri_colors[slot] = rgb565(panel.MATH_CLR)
                pri_mask |= 1 << slot
                pri_thick |= 1 << slot
                legend_items.append((f"MATH {config.math.upper()}", FG_MATH, "─"))

            # Hardware 512x128 DPO phosphor density plane
            dpo = snap.get("pl_dpo")
            if dpo is not None and dpo.shape == (512, 128) and np.any(dpo):
                dens_en = True
                dens_kind = DENS_DPO_512X128
                dens_cmap = 1  # Phosphor colormap
                raw_w = np.ascontiguousarray(dpo, dtype=np.uint8).reshape(-1).view(np.uint32)
                dens_cmd = np.concatenate([
                    np.array([OP_DENSITY | (DENS_DPO_512X128 << 8) | (raw_w.size << 16)], dtype=np.uint32),
                    raw_w,
                ])

            # Trigger guide lines
            trig_on = True
            trig_u = max(0.0, min(1.0, 0.5 + config.h_pos))
            tg = config.ch_gains[config.trig_src]
            toff = config.ch_offsets[config.trig_src]
            tvd = 0.25 / tg
            ttop = (GRID_VDIVS / 2 - toff) * tvd
            tbot = (-GRID_VDIVS / 2 - toff) * tvd
            trig_xy = (
                int(round(plot_x + plot_w * trig_u)),
                int(round(plot_y + plot_h * max(0.0, min(1.0, (ttop - config.level) / (ttop - tbot))))),
            )

        elif view_mode == VIEW_XY:
            samples = snap["scope_samples"]
            xch, ych = config.xy_pair
            legend_items.append((f"X:{panel.CH_NAMES[xch]}", FG_CH[xch], "━"))
            legend_items.append((f"Y:{panel.CH_NAMES[ych]}", FG_CH[ych], "━"))
            if samples is not None:
                plane = _xy_density_256x256(samples[xch], samples[ych], config.ch_gains[xch], config.ch_gains[ych])
                dens_en = True
                dens_kind = DENS_XY_256X256
                dens_cmap = 1
                raw_w = np.ascontiguousarray(plane, dtype=np.uint8).reshape(-1).view(np.uint32)
                dens_cmd = np.concatenate([
                    np.array([OP_DENSITY | (DENS_XY_256X256 << 8) | (raw_w.size << 16)], dtype=np.uint32),
                    raw_w,
                ])

        else:  # VIEW_VNA
            if snap["network"] is not None:
                freq, s, _ = snap["network"]
                half_h = plot_h // 2
                s_labels = ("S11", "S21", "S12", "S22")
                for i, (out_p, in_p) in enumerate(((0, 0), (1, 0), (0, 1), (1, 1))):
                    vals = s[:, out_p, in_p]
                    gain = 20.0 * np.log10(np.maximum(np.abs(vals), 1e-10))
                    phase = np.angle(vals, deg=True)
                    # Top pane: Magnitude (-70..+10 dB) in Primary slot
                    mag_cols = _pack_trace_cols(gain, -70.0, 10.0, plot_h, MAX_TRACE_COLS,
                                                axis_x=freq, y_offset=0, pane_h=half_h - 1)
                    trace_cmds.append(np.array([OP_TRACE_PRI | (i << 8) | (MAX_TRACE_COLS << 16)], dtype=np.uint32))
                    trace_cmds.append(mag_cols)
                    pri_mask |= 1 << i
                    pri_thick |= 1 << i

                    # Bottom pane: Phase (-180..+180 deg) in Secondary slot with clean wraparound breaks!
                    x_dst = np.linspace(float(freq[0]), float(freq[-1]), MAX_TRACE_COLS, dtype=np.float64)
                    ph_unw = np.unwrap(np.radians(phase.astype(np.float64)))
                    ph_i_unw = np.interp(x_dst, freq.astype(np.float64), ph_unw)
                    ph_i = ((np.degrees(ph_i_unw) + 180.0) % 360.0) - 180.0
                    wrap_brk = np.zeros(MAX_TRACE_COLS, dtype=bool)
                    wrap_brk[1:] = np.abs(np.diff(ph_i)) > 180.0
                    ph_cols = _pack_trace_cols(ph_i, -180.0, 180.0, plot_h, MAX_TRACE_COLS,
                                               y_offset=half_h + 2, pane_h=half_h - 2, break_mask=wrap_brk)
                    trace_cmds.append(np.array([OP_TRACE_SEC | (i << 8) | (MAX_TRACE_COLS << 16)], dtype=np.uint32))
                    trace_cmds.append(ph_cols)
                    sec_colors[i] = rgb565(panel.CH_COLORS[i])
                    sec_mask |= 1 << i
                    sec_styles |= (SEC_STYLE_SOLID & 0xF) << (4 * i)
                    legend_items.append((s_labels[i], FG_CH[i], "━"))

        # --- Build & incrementally diff 240x68 HUD grid ---
        hud_grid = self._build_hud_grid(
            snap, views=views, hover_id=hover_id, tx_enabled=tx_enabled,
            tab=tab, menu_open=menu_open, dp_fps=dp_fps, dsp_fps=dsp_fps,
            peak_boxes=peak_boxes, legend_items=legend_items,
        )

        # --- Pack OP_FRAME_HDR (25 u32 words) ---
        cursor_en = pointer is not None
        mx, my = (int(pointer[0]), int(pointer[1])) if cursor_en else (0, 0)
        flags = (
            (view_mode & 3)
            | ((1 if wf_on else 0) << 2)
            | ((1 if menu_open else 0) << 3)
            | ((1 if dens_en else 0) << 4)
            | ((dens_cmap & 1) << 5)
            | ((1 if scope_512 else 0) << 6)
            | ((1 if (config.cursors and view_mode in (VIEW_SPECTRUM, VIEW_SCOPE)) else 0) << 7)
            | ((1 if trig_on else 0) << 8)
            | ((1 if cursor_en else 0) << 9)
            | ((1 if mkr_a_on else 0) << 10)
            | ((1 if mkr_b_on else 0) << 11)
            | ((pri_mask & 0xF) << 12)
            | ((sec_mask & 0xF) << 16)
            | ((pri_thick & 0xF) << 20)
            | ((peaks_mask & 0xF) << 24)
            | ((dens_kind & 3) << 28)
        )

        n_trace = SCOPE_COLS if scope_512 else MAX_TRACE_COLS
        trace_step_q16 = int((n_trace << 16) // max(1, plot_w))
        dens_w = 512 if dens_kind == DENS_DPO_512X128 else 256
        dens_h = 256 if dens_kind == DENS_XY_256X256 else 128
        dens_xstep_q16 = int((dens_w << 16) // max(1, plot_w))
        dens_ystep_q16 = int((dens_h << 16) // max(1, plot_h))
        wf_xstep_q16 = int((WF_COLS << 16) // max(1, plot_w))

        cur_x1 = int(round(plot_x + plot_w * config.cx1))
        cur_x2 = int(round(plot_x + plot_w * config.cx2))
        cur_y1 = int(round(plot_y + plot_h * config.cy1))
        cur_y2 = int(round(plot_y + plot_h * config.cy2))

        hdr = np.array([
            (HDR_MAGIC_HI << 16) | (self._seq << 8) | OP_FRAME_HDR,
            addr & 0xFFFF_FFFF,
            (addr >> 32) & 0xFFFF_FFFF,
            flags & 0xFFFF_FFFF,
            (mx & 0xFFF) | ((my & 0xFFF) << 16),
            (plot_x & 0xFFF) | ((plot_y & 0xFFF) << 16),
            (plot_w & 0xFFF) | ((plot_h & 0xFFF) << 16),
            trace_step_q16,
            dens_xstep_q16,
            dens_ystep_q16,
            wf_xstep_q16,
            (trig_xy[0] & 0xFFF) | ((trig_xy[1] & 0xFFF) << 16),
            (cur_x1 & 0xFFF) | ((cur_x2 & 0xFFF) << 16),
            (cur_y1 & 0xFFF) | ((cur_y2 & 0xFFF) << 16),
            (mkr_a_xy[0] & 0xFFF) | ((mkr_a_xy[1] & 0xFFF) << 16),
            (mkr_b_xy[0] & 0xFFF) | ((mkr_b_xy[1] & 0xFFF) << 16),
            (pk_xy[0][0] & 0xFFF) | ((pk_xy[0][1] & 0xFFF) << 16),
            (pk_xy[1][0] & 0xFFF) | ((pk_xy[1][1] & 0xFFF) << 16),
            (pk_xy[2][0] & 0xFFF) | ((pk_xy[2][1] & 0xFFF) << 16),
            (pk_xy[3][0] & 0xFFF) | ((pk_xy[3][1] & 0xFFF) << 16),
            (pri_colors[0] & 0xFFFF) | ((pri_colors[1] & 0xFFFF) << 16),
            (pri_colors[2] & 0xFFFF) | ((pri_colors[3] & 0xFFFF) << 16),
            (sec_colors[0] & 0xFFFF) | ((sec_colors[1] & 0xFFFF) << 16),
            (sec_colors[2] & 0xFFFF) | ((sec_colors[3] & 0xFFFF) << 16),
            sec_styles & 0xFFFF_FFFF,
        ], dtype=np.uint32)

        stream_parts: list[np.ndarray] = [hdr]
        self._emit_hud_diff(stream_parts, hud_grid)
        stream_parts.extend(trace_cmds)
        if dens_cmd is not None:
            stream_parts.append(dens_cmd)
        stream_parts.extend(chunks)
        stream_parts.append(np.array([OP_RENDER], dtype=np.uint32))
        return np.concatenate(stream_parts)
