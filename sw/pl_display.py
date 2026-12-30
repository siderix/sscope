# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
"""Host command-stream encoder & driver for the FPGA PL 1080p60 SGL 2D display renderer (`sscope_display_pl`).

Translates live instrument snapshots (`Bench` / `PlCapture` / `Demo`) and interactive UI state
into compact 32-bit AXI-Stream scene packets for `disp_dma` MM2S -> `sscope_display_pl` ->
`disp_datamover` S2MM -> ZynqMP PS `S_AXI_HP2_FPD` DDR4 DRM PRIME framebuffers.

Uses pixel-exact SGL 2D UI rectangles (`OP_UI_RECTS`) and 4-bit antialiased TrueType text spans
(`OP_UI_TEXT_SPANS` + `OP_UI_TEXT_BUF`) aligned 1:1 to `panel.py`'s Keysight/Tektronix benchtop
layout. Zero ARM pixel rendering, zero 4 MiB cache flushes, and zero ARM waterfall scrolling!
"""

from __future__ import annotations

import numpy as np

from canvas_sw import rgb565
from measure import GRID_HDIVS, GRID_VDIVS, effective_band, envelope
import panel

# Screen & hardware geometry (exact match with `rtl/core/sscope_display_pl.v`)
SCREEN_W = 1920
SCREEN_H = 1080
MAX_UI_RECTS = 256
MAX_UI_SPANS = 256
MAX_TEXT_BYTES = 4096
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
OP_UI_RECTS = 0x02
OP_UI_TEXT_SPANS = 0x03
OP_TRACE_PRI = 0x04
OP_TRACE_SEC = 0x05
OP_DENSITY = 0x06
OP_WF_CLEAR = 0x07
OP_WF_PUSH = 0x08
OP_RENDER = 0x09
OP_UI_TEXT_BUF = 0x0A

HDR_MAGIC_HI = 0x5344  # "SD"
DONE_MAGIC_HI = 0x4450  # "DP"

# SGL 2D UI Rectangle flags (`w0[31:22]`)
UI_RECT_BDR = 1 << 0
UI_RECT_TOP3 = 1 << 1
UI_RECT_BOT2 = 1 << 2
UI_RECT_OVER = 1 << 3
UI_RECT_FILL = 1 << 4

# Hardware 4-bit antialiased TrueType font IDs (baked into `sscope_display_pl` BRAM)
FONT_SANS_12 = 0       # LiberationSans-Regular 12px
FONT_SANS_BOLD_13 = 1  # LiberationSans-Bold 13px
FONT_MONO_12 = 2       # DejaVuSansMono 12px (tabular ticks & numeric readouts)
FONT_BOLD_15 = 3       # LiberationSans-Bold 15px (brand, card titles, primary values)

# Exact baked integer font cap bounds `(cap_top, cap_bot)` and glyph advances (single source with RTL!)
_FONT_CAPS = (
    (2, 11),  # FONT_SANS_12
    (2, 12),  # FONT_SANS_BOLD_13
    (3, 12),  # FONT_MONO_12
    (2, 13),  # FONT_BOLD_15
)

_FONT_ADVS = (
    bytes([6, 8, 7, 7, 8, 5, 7, 4, 10, 10, 8, 8, 8, 8, 6, 6, 7, 12, 7, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6,
           3, 3, 4, 7, 7, 11, 8, 2, 4, 4, 5, 7, 3, 4, 3, 3, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 3, 3, 7, 7, 7, 7,
           12, 8, 8, 9, 9, 8, 7, 9, 9, 3, 6, 8, 7, 10, 9, 9, 8, 9, 9, 8, 7, 9, 8, 11, 8, 8, 7, 3, 3, 3, 6, 7,
           4, 7, 7, 6, 7, 7, 3, 7, 7, 3, 3, 6, 3, 10, 7, 7, 7, 7, 4, 6, 3, 7, 6, 9, 6, 6, 6, 4, 3, 4, 7, 6]),
    bytes([6, 9, 9, 7, 10, 5, 8, 4, 10, 11, 9, 9, 9, 9, 6, 6, 8, 13, 9, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6,
           4, 4, 6, 7, 7, 12, 9, 3, 4, 4, 5, 8, 4, 4, 4, 4, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 4, 4, 8, 8, 8, 8,
           13, 9, 9, 9, 9, 9, 8, 10, 9, 4, 7, 9, 8, 11, 9, 10, 9, 10, 9, 9, 8, 9, 9, 12, 9, 9, 8, 4, 4, 4, 8, 7,
           4, 7, 8, 7, 8, 7, 4, 8, 8, 4, 4, 7, 4, 12, 8, 8, 8, 8, 5, 7, 4, 8, 7, 10, 7, 7, 6, 5, 4, 5, 8, 6]),
    bytes([6, 8, 7, 7, 8, 7, 7, 7, 10, 10, 8, 8, 8, 8, 6, 6, 7, 7, 7, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6,
           7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7,
           7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7,
           7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 6]),
    bytes([6, 11, 10, 8, 12, 6, 9, 5, 12, 13, 11, 11, 11, 11, 7, 7, 9, 15, 10, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6,
           4, 5, 7, 8, 8, 13, 11, 4, 5, 5, 6, 9, 4, 5, 4, 4, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 5, 5, 9, 9, 9, 9,
           15, 11, 11, 11, 11, 10, 9, 12, 11, 4, 8, 11, 9, 12, 11, 12, 10, 12, 11, 10, 9, 11, 10, 14, 10, 10, 9, 5, 4, 5, 9, 8,
           5, 8, 9, 8, 9, 8, 5, 9, 9, 4, 4, 8, 4, 13, 9, 9, 9, 9, 6, 8, 5, 9, 8, 12, 8, 8, 8, 6, 4, 6, 9, 6]),
)

# Special benchtop glyphs mapped to slots 1..=18 in the hardware TrueType atlas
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
    "—": 17,
    "–": 16,
    "β": 18,
    "│": ord("|"),
    "→": 14,
    "•": 7,
}


def encode_char(ch: str) -> int:
    """Map Unicode character to 7-bit hardware TrueType glyph index."""
    if ch in _GLYPH_MAP:
        return _GLYPH_MAP[ch]
    o = ord(ch)
    if 32 <= o <= 126:
        return o
    return 32


def measure_pl_text(text: str, font_id: int) -> int:
    """Exact rendered pixel width of `text` in hardware font `font_id`."""
    advs = _FONT_ADVS[font_id & 3]
    return sum(advs[encode_char(ch)] for ch in str(text))


def center_y_for_font(box_y: int, box_h: int, font_id: int) -> int:
    """Return top `y_px` optically centering `font_id` cap-height inside `[box_y, box_y + box_h)`."""
    ct, cb = _FONT_CAPS[font_id & 3]
    cap_h = cb - ct
    return int(box_y + (box_h - cap_h) // 2 - ct)


def mid_y_for_font(center_y: int, font_id: int) -> int:
    """Return top `y_px` optically centering `font_id` cap-height around horizontal line `center_y`."""
    ct, cb = _FONT_CAPS[font_id & 3]
    return int(center_y - (ct + cb) // 2)


def pack_ui_rect(
    x: int,
    y: int,
    w: int,
    h: int,
    *,
    fill: int | None = None,
    border: int | None = None,
    top_accent: int | None = None,
    bot_accent: int | None = None,
    over_plot: bool = False,
) -> tuple[int, int, int, int] | None:
    """Pack one pixel-exact SGL 2D UI rectangle into 4 × `u32` words `[w0, w1, w2, w3]`."""
    x0 = max(0, min(SCREEN_W, int(round(x))))
    y0 = max(0, min(SCREEN_H, int(round(y))))
    x1 = max(0, min(SCREEN_W, int(round(x + w))))
    y1 = max(0, min(SCREEN_H, int(round(y + h))))
    if x1 <= x0 or y1 <= y0:
        return None
    flags = 0
    fill_565 = 0
    bdr_565 = 0
    acc_565 = 0
    if fill is not None:
        flags |= UI_RECT_FILL
        fill_565 = int(rgb565(fill))
    if border is not None:
        flags |= UI_RECT_BDR
        bdr_565 = int(rgb565(border))
    if top_accent is not None:
        flags |= UI_RECT_TOP3
        acc_565 = int(rgb565(top_accent))
    if bot_accent is not None:
        flags |= UI_RECT_BOT2
        acc_565 = int(rgb565(bot_accent))
    if over_plot:
        flags |= UI_RECT_OVER
    w0 = (x0 & 0x7FF) | ((y0 & 0x7FF) << 11) | ((flags & 0x3FF) << 22)
    w1 = (x1 & 0x7FF) | ((y1 & 0x7FF) << 11)
    w2 = (fill_565 & 0xFFFF) | ((bdr_565 & 0xFFFF) << 16)
    w3 = acc_565 & 0xFFFF
    return (w0, w1, w2, w3)


class _UiSceneBuilder:
    """Collects pixel-exact SGL 2D rectangles and 4-bit antialiased TrueType text spans."""

    def __init__(self) -> None:
        self.rects: list[tuple[int, int, int, int]] = []
        self.spans: list[tuple[int, int]] = []
        self.text_bytes = bytearray()

    def rect(
        self,
        x: int,
        y: int,
        w: int,
        h: int,
        *,
        fill: int | None = None,
        border: int | None = None,
        top_accent: int | None = None,
        bot_accent: int | None = None,
        over_plot: bool = False,
    ) -> None:
        if len(self.rects) >= MAX_UI_RECTS:
            return
        packed = pack_ui_rect(
            x, y, w, h,
            fill=fill, border=border, top_accent=top_accent, bot_accent=bot_accent,
            over_plot=over_plot,
        )
        if packed is not None:
            self.rects.append(packed)

    def text(
        self,
        x: int,
        y: int,
        s: str,
        rgb: int,
        *,
        font: int = FONT_SANS_BOLD_13,
        align: str = "left",
        over_plot: bool = False,
        max_w: int | None = None,
    ) -> None:
        if len(self.spans) >= MAX_UI_SPANS or not s:
            return
        txt = str(s)
        advs = _FONT_ADVS[font & 3]
        codes = [encode_char(ch) for ch in txt]
        if max_w is not None:
            acc = 0
            trimmed = []
            for c in codes:
                w = advs[c]
                if acc + w > max_w:
                    break
                trimmed.append(c)
                acc += w
            codes = trimmed
        if not codes:
            return
        if len(codes) > 127:
            codes = codes[:127]
        rem = MAX_TEXT_BYTES - len(self.text_bytes)
        if rem <= 0:
            return
        if len(codes) > rem:
            codes = codes[:rem]
        tw = sum(advs[c] for c in codes)
        xi = int(round(x))
        if align == "center":
            xi -= tw // 2
        elif align == "right":
            xi -= tw
        xi = max(0, min(SCREEN_W - 1, xi))
        yi = max(0, min(SCREEN_H - 16, int(round(y))))
        off = len(self.text_bytes)
        self.text_bytes.extend(codes)
        w0 = (
            (xi & 0x7FF)
            | ((yi & 0x7FF) << 11)
            | ((font & 3) << 22)
            | ((1 if over_plot else 0) << 24)
            | ((len(codes) & 0x7F) << 25)
        )
        w1 = (int(rgb565(rgb)) & 0xFFFF) | ((off & 0xFFF) << 16)
        self.spans.append((w0, w1))

    def text_centered_in(
        self,
        bx: int,
        by: int,
        bw: int,
        bh: int,
        s: str,
        rgb: int,
        *,
        font: int = FONT_SANS_BOLD_13,
        over_plot: bool = False,
        pad_x: int = 4,
    ) -> None:
        self.text(
            bx + bw // 2,
            center_y_for_font(by, bh, font),
            s,
            rgb,
            font=font,
            align="center",
            over_plot=over_plot,
            max_w=max(8, bw - 2 * pad_x),
        )


def _pack_trace_cols(
    vals: np.ndarray,
    low: float,
    high: float,
    plot_h: int,
    n_cols: int,
    *,
    axis_x: np.ndarray | None = None,
    detector: str = "minmax",
    y_offset: int = 0,
    pane_h: int | None = None,
    break_mask: np.ndarray | None = None,
) -> np.ndarray:
    """Compress 1D waveform/spectrum array into `n_cols` packed `[hi:11 | lo:11]` column spans."""
    out = np.full(n_cols, 2047, dtype=np.uint32)
    if vals is None or vals.size < 2:
        return out

    ph = int(pane_h if pane_h is not None else plot_h)
    span = max(float(high - low), 1e-12)
    n_in = vals.size

    if axis_x is not None and axis_x.size == n_in:
        x0 = float(axis_x[0])
        x1 = float(axis_x[-1])
        x_dst = np.linspace(x0, x1, n_cols, dtype=np.float64)
        if n_in > n_cols * 2 and detector in ("max", "min"):
            edges = np.searchsorted(axis_x, np.linspace(x0, x1, n_cols + 1))
            edges = np.clip(edges, 0, n_in)
            lo_v = np.empty(n_cols, dtype=np.float64)
            hi_v = np.empty(n_cols, dtype=np.float64)
            for k in range(n_cols):
                a, b = int(edges[k]), int(edges[k + 1])
                if b <= a:
                    idx = min(n_in - 1, a)
                    v = float(vals[idx])
                    lo_v[k] = v
                    hi_v[k] = v
                else:
                    sl = vals[a:b]
                    v = float(np.max(sl) if detector == "max" else np.min(sl))
                    lo_v[k] = v
                    hi_v[k] = v
            v_lo, v_hi = lo_v, hi_v
        else:
            yi = np.interp(x_dst, axis_x.astype(np.float64), vals.astype(np.float64))
            v_lo = yi
            v_hi = yi
    elif n_in > n_cols:
        edges = np.linspace(0, n_in, n_cols + 1, dtype=np.int32)
        if detector == "max":
            v = np.maximum.reduceat(vals, edges[:-1]).astype(np.float64)
            v_lo, v_hi = v, v
        elif detector == "min":
            v = np.minimum.reduceat(vals, edges[:-1]).astype(np.float64)
            v_lo, v_hi = v, v
        else:
            v_lo = np.minimum.reduceat(vals, edges[:-1]).astype(np.float64)
            v_hi = np.maximum.reduceat(vals, edges[:-1]).astype(np.float64)
    else:
        xp = np.linspace(0.0, float(n_in - 1), n_cols, dtype=np.float64)
        yi = np.interp(xp, np.arange(n_in, dtype=np.float64), vals.astype(np.float64))
        v_lo, v_hi = yi, yi

    bad = ~(np.isfinite(v_lo) & np.isfinite(v_hi))
    y_top = np.rint(y_offset + (ph - 1) * np.clip((high - v_hi) / span, 0.0, 1.0)).astype(np.int32)
    y_bot = np.rint(y_offset + (ph - 1) * np.clip((high - v_lo) / span, 0.0, 1.0)).astype(np.int32)
    y_lo = np.minimum(y_top, y_bot)
    y_hi = np.maximum(y_top, y_bot)

    # Connect adjacent columns vertically so steep slopes & square edges stay solid
    conn_ok = ~bad
    conn_ok[1:] &= ~bad[:-1]
    if break_mask is not None:
        conn_ok &= ~break_mask
    prev_lo = np.empty_like(y_lo)
    prev_hi = np.empty_like(y_hi)
    prev_lo[0], prev_hi[0] = y_lo[0], y_hi[0]
    prev_lo[1:], prev_hi[1:] = y_lo[:-1], y_hi[:-1]
    y_lo_c = np.where(conn_ok, np.minimum(y_lo, prev_hi), y_lo)
    y_hi_c = np.where(conn_ok, np.maximum(y_hi, prev_lo), y_hi)

    y_lo_c = np.clip(y_lo_c, 0, min(1023, plot_h - 1))
    y_hi_c = np.clip(y_hi_c, 0, min(1023, plot_h - 1))
    packed = (y_lo_c.astype(np.uint32) & 0x7FF) | ((y_hi_c.astype(np.uint32) & 0x7FF) << 11)
    out[~bad] = packed[~bad]
    return out


def _pack_envelope_cols(
    s_min: np.ndarray,
    s_max: np.ndarray,
    low: float,
    high: float,
    plot_h: int,
    n_cols: int,
) -> np.ndarray:
    """Pack Scope min/max envelope bounds `[y_hi << 11 | y_lo]` for translucent hardware shading."""
    out = np.full(n_cols, 2047, dtype=np.uint32)
    if s_min is None or s_max is None or s_min.size < 2:
        return out
    n_in = s_min.size
    if n_in > n_cols:
        edges = np.linspace(0, n_in, n_cols + 1, dtype=np.int32)
        v_lo = np.minimum.reduceat(s_min, edges[:-1]).astype(np.float64)
        v_hi = np.maximum.reduceat(s_max, edges[:-1]).astype(np.float64)
    else:
        xp = np.linspace(0.0, float(n_in - 1), n_cols, dtype=np.float64)
        idx = np.arange(n_in, dtype=np.float64)
        v_lo = np.interp(xp, idx, s_min.astype(np.float64))
        v_hi = np.interp(xp, idx, s_max.astype(np.float64))
    span = max(float(high - low), 1e-12)
    y_top = np.clip(np.rint((plot_h - 1) * (high - v_hi) / span).astype(np.int32), 0, min(1023, plot_h - 1))
    y_bot = np.clip(np.rint((plot_h - 1) * (high - v_lo) / span).astype(np.int32), 0, min(1023, plot_h - 1))
    y_lo = np.minimum(y_top, y_bot).astype(np.uint32)
    y_hi = np.maximum(y_top, y_bot).astype(np.uint32)
    return (y_lo & 0x7FF) | ((y_hi & 0x7FF) << 11)


def _xy_density_256x256(xs: np.ndarray, ys: np.ndarray, gx: float, gy: float) -> np.ndarray:
    """Histogram XY Lissajous pairs into `(256, 256)` uint8 phosphor plane (`[col, row]`)."""
    plane = np.zeros((256, 256), dtype=np.uint8)
    if xs is None or ys is None or xs.size == 0:
        return plane
    step = max(1, xs.size // 4096)
    xv = np.clip(xs[::step] * gx, -1.0, 1.0)
    yv = np.clip(ys[::step] * gy, -1.0, 1.0)
    ix = np.clip(np.rint(127.5 + 126.5 * xv).astype(np.int32), 0, 255)
    iy = np.clip(np.rint(127.5 - 126.5 * yv).astype(np.int32), 0, 255)
    for x0, y0 in zip(ix, iy):
        v = int(plane[x0, y0]) + 16
        plane[x0, y0] = 63 if v > 63 else v
        if x0 + 1 < 256:
            v2 = int(plane[x0 + 1, y0]) + 8
            plane[x0 + 1, y0] = 63 if v2 > 63 else v2
        if y0 + 1 < 256:
            v3 = int(plane[x0, y0 + 1]) + 8
            plane[x0, y0 + 1] = 63 if v3 > 63 else v3
    return plane


def _place_pl_peak_labels(peaks, f0, fspan, top_db, bot_db, px0, py0, pw, ph, avoid=()):
    """Collision-free screen boxes `(px, py, lx, ly, bw, bh, lbl)` sized with exact hardware font metrics."""
    placed = list(avoid)
    out = []
    db_span = max(top_db - bot_db, 1.0)
    for idx_p, pk in enumerate(peaks[:4]):
        px = px0 + pw * (pk["freq_hz"] - f0) / max(fspan, 1.0)
        py = py0 + ph * max(0.0, min(1.0, (top_db - pk["db"]) / db_span))
        lbl = f"M{idx_p + 1} {pk['freq_hz'] / 1e6:.2f}M"
        lw = measure_pl_text(lbl, FONT_MONO_12)
        bw, bh = lw + 12, 20
        candidates = (
            (px - bw / 2, py - bh - 7),
            (px + 10, py - bh / 2),
            (px - bw - 10, py - bh / 2),
            (px - bw / 2, py + 10),
            (px - bw / 2, py - 2 * bh - 10),
            (px + 10, py - bh - 12),
            (px - bw - 10, py - bh - 12),
            (px - bw / 2, py + bh + 12),
            (px + 10, py + 10),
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
            ly = int(round(max(py0 + 36, min(py0 + ph - bh - 6, py0 + 36 + idx_p * (bh + 4)))))
            chosen = (lx, ly)
        placed.append((chosen[0], chosen[1], bw, bh))
        out.append((px, py, chosen[0], chosen[1], bw, bh, lbl))
    return out


class PlDisplayEncoder:
    """Stateful incremental scene encoder for `sscope_display_pl` (SGL 2D pixel-exact UI)."""

    def __init__(self) -> None:
        self._seq = 0
        self._prev_rects_bytes: bytes | None = None
        self._prev_spans_bytes: bytes | None = None
        self._prev_text_bytes: bytes | None = None
        self._prev_trace_key = None
        self._wf_last_frame = -1
        self._wf_last_key = None

    def reset_cache(self) -> None:
        self._prev_rects_bytes = None
        self._prev_spans_bytes = None
        self._prev_text_bytes = None
        self._prev_trace_key = None
        self._wf_last_frame = -1
        self._wf_last_key = None

    def _draw_softkey(self, ui: _UiSceneBuilder, k: panel.Softkey, hovered: bool) -> None:
        x, y, w, h = k.x, k.y, k.w, k.h
        if k.kind == "mode":
            bg = panel.BTN_ON if k.active else (panel.BTN_HOVER if hovered else panel.BAR_WELL)
            bdr = panel.BORDER_HI if (hovered and not k.active) else None
            bot_acc = k.accent if k.active else None
            ui.rect(x, y, w, h, fill=bg, border=bdr, bot_accent=bot_acc)
            ui.text_centered_in(
                x, y, w, h, k.label,
                panel.TEXT if k.active else panel.MUTED,
                font=FONT_SANS_BOLD_13,
            )
            return

        if k.kind == "acq":
            if k.id == "acq:runstop":
                bg = (0x103420 if k.active else 0x3A1418) if not hovered else (0x16442A if k.active else 0x4A1B20)
                ui.rect(x, y, w, h, fill=bg, border=k.accent)
                ui.text_centered_in(x, y, w, h, k.label, k.accent, font=FONT_SANS_BOLD_13)
                return
            bg = 0x34240A if k.active else (panel.BTN_HOVER if hovered else panel.BTN)
            bdr = k.accent if k.active else (panel.BORDER_HI if hovered else panel.BORDER)
            ui.rect(x, y, w, h, fill=bg, border=bdr)
            ui.text_centered_in(
                x, y, w, h, k.label,
                k.accent if k.active else panel.TEXT,
                font=FONT_SANS_BOLD_13,
            )
            return

        if k.kind == "menu":
            bg = panel.BTN_HOVER if hovered else (panel.CARD_SEL if k.active else panel.BTN)
            bdr = panel.ACCENT if hovered else panel.BORDER
            ui.rect(x, y, w, h, fill=bg, border=bdr)
            ui.text_centered_in(
                x, y, w, h, k.label,
                panel.TEXT if k.active else panel.MUTED,
                font=FONT_SANS_BOLD_13,
            )
            return

        if k.kind == "card":
            bg = panel.CARD_SEL if (k.selected or hovered) else panel.CARD
            top_clr = k.accent if k.active else panel.BORDER_HI
            bdr = k.accent if k.selected else (panel.BORDER_HI if hovered else panel.BORDER)
            ui.rect(x, y, w, h, fill=bg, border=bdr, top_accent=top_clr)
            if k.active and k.selected:
                ui.rect(x + w - 18, y + 14, 7, 7, fill=k.accent)
            ui.text(x + 10, y + 12, k.label, k.accent if k.active else panel.MUTED, font=FONT_BOLD_15, max_w=w - 30)
            val_font = FONT_BOLD_15 if measure_pl_text(k.value, FONT_BOLD_15) <= (w - 18) else FONT_MONO_12
            ui.text(x + 10, y + 46, k.value, panel.TEXT if k.active else panel.DIM, font=val_font, max_w=w - 18)
            sub_clr = panel.STOP_CLR if "CLIP" in k.sub else (panel.WARN if "TRIG" in k.sub else panel.MUTED)
            ui.text(x + 10, y + 80, k.sub, sub_clr, font=FONT_SANS_12, max_w=w - 18)
            return

        if k.kind == "tab":
            bg = panel.CARD_SEL if k.active else (panel.BTN_HOVER if hovered else panel.RAIL_BG)
            ui.rect(x, y, w, h, fill=bg, bot_accent=(k.accent if k.active else panel.BORDER))
            tf = FONT_SANS_BOLD_13 if measure_pl_text(k.label, FONT_SANS_BOLD_13) <= (w - 4) else FONT_SANS_12
            ui.text_centered_in(
                x, y, w, h, k.label,
                panel.TEXT if k.active else panel.MUTED,
                font=tf, pad_x=2,
            )
            return

        if k.kind == "toggle":
            bg = panel.CARD_SEL if k.active else (panel.BTN_HOVER if hovered else panel.CARD)
            bdr = k.accent if k.active else (panel.BORDER_HI if hovered else panel.BORDER)
            ui.rect(x, y, w, h, fill=bg, border=bdr)
            pw, ph = 48, 22
            px, py = x + w - pw - 9, y + (h - ph) // 2
            ui.text(
                x + 11, center_y_for_font(y, h, FONT_SANS_BOLD_13), k.label,
                panel.TEXT if k.active else panel.MUTED,
                font=FONT_SANS_BOLD_13, max_w=w - pw - 24,
            )
            ui.rect(
                px, py, pw, ph,
                fill=(0x162E44 if k.active else panel.BAR_WELL),
                border=(k.accent if k.active else panel.BORDER),
            )
            ui.text_centered_in(
                px, py, pw, ph, k.value,
                k.accent if k.active else panel.DIM,
                font=FONT_MONO_12,
            )
            return

        if k.kind == "step_btn":
            bg = panel.BTN_HOVER if hovered else panel.BTN
            ui.rect(x, y, w, h, fill=bg, border=(k.accent if hovered else panel.BORDER_HI))
            ui.text_centered_in(x, y, w, h, k.label, panel.TEXT, font=FONT_BOLD_15)
            return

        if k.kind == "step_val":
            bg = panel.CARD_SEL if k.active else (panel.BTN_HOVER if hovered else panel.BAR_WELL)
            bdr = k.accent if (k.active or hovered) else panel.BORDER
            ui.rect(x, y, w, h, fill=bg, border=bdr)
            ui.text_centered_in(
                x, y, w, h, k.label,
                k.accent if k.active else panel.TEXT,
                font=FONT_MONO_12,
            )
            return

        if k.kind == "seg":
            if k.disabled:
                bg = panel.BAR_WELL
                fg = k.accent if k.active else panel.DIM
                bdr = k.accent if k.active else panel.BORDER
            else:
                bg = panel.BTN_ON if k.active else (panel.BTN_HOVER if hovered else panel.BTN)
                fg = k.accent if k.active else (panel.TEXT if hovered else panel.MUTED)
                bdr = k.accent if k.active else (panel.BORDER_HI if hovered else panel.BORDER)
            ui.rect(x, y, w, h, fill=bg, border=bdr, bot_accent=(k.accent if k.active else None))
            ui.text_centered_in(x, y, w, h, k.label, fg, font=FONT_SANS_BOLD_13)
            return

        # Default action button
        bg = panel.BTN_ON if k.active else (panel.BTN_HOVER if hovered else panel.BTN)
        bdr = k.accent if (k.active or hovered) else panel.BORDER_HI
        ui.rect(x, y, w, h, fill=bg, border=bdr)
        ui.text_centered_in(
            x, y, w, h, k.label,
            k.accent if k.active else panel.TEXT,
            font=FONT_SANS_BOLD_13,
        )

    def _build_ui_scene(
        self,
        snap: dict,
        *,
        views: tuple[str, ...],
        hover_id: str | None,
        tx_enabled: bool,
        tab: str | None,
        menu_open: bool,
        dp_fps: float | None,
        dsp_fps: float | None,
        plot_x: int,
        plot_y: int,
        plot_w: int,
        plot_h: int,
        peak_boxes: list,
        legend_items: list[tuple[str, int, str]],
        warn_rect: tuple[int, int, int, int] | None,
        warn_txt: str | None,
    ) -> _UiSceneBuilder:
        """Build complete pixel-exact 1920x1080 SGL 2D UI scene matching `panel.py`."""
        ui = _UiSceneBuilder()
        config = snap["controls"]
        fs = snap["fs"]
        passband = snap["passband"]
        clip = tuple(snap["clipped"])
        active_tab = panel.resolve_tab(config.view, tab)
        meas = snap.get("readout_measurements", snap["measurements"])
        cur_ro = snap["cursors_readout"]
        mw = panel.meas_width(menu_open)

        # --- TIER 1: Top Instrument Application Bar (y = 0..46; background & divider built into hardware!) ---
        # Signature 5-bar cyan sScope emblem (pure SGL 2D rects!)
        for i, bh in enumerate((9, 18, 26, 15, 10)):
            ui.rect(14 + 6 * i, 23 - bh // 2, 3, bh, fill=panel.ACCENT)
        ui.text(50, center_y_for_font(0, panel.TOP_H, FONT_BOLD_15), "sScope", panel.TEXT, font=FONT_BOLD_15)
        ui.rect(134, 9, 1, 28, fill=panel.BORDER_HI)

        # Mode switcher container well
        avail = [v for v in ("spectrum", "scope", "xy", "network") if v in views]
        mode_w = sum({"spectrum": 96, "scope": 72, "xy": 46, "network": 58}[v] + 4 for v in avail) + 4
        ui.rect(144, 5, mode_w, 36, fill=panel.BAR_WELL, border=panel.BORDER)
        ui.rect(1462, 9, 1, 28, fill=panel.BORDER_HI)
        ui.rect(1774, 9, 1, 28, fill=panel.BORDER_HI)

        # RX-ONLY / TX-ARMED safety pill
        rx_bg = 0x0D2418 if not tx_enabled else 0x352108
        rx_fg = panel.RUN_CLR if not tx_enabled else panel.WARN
        ui.rect(468, 11, 74, 24, fill=rx_bg, border=rx_fg)
        ui.text_centered_in(468, 11, 74, 24, "RX ONLY" if not tx_enabled else "TX ARMED", rx_fg, font=FONT_SANS_BOLD_13)

        # Source badge
        source = str(snap["source"])
        src_fg = panel.WARN if source == "DEMO" else panel.ACCENT
        src_w = max(86, measure_pl_text(source, FONT_SANS_BOLD_13) + 18)
        ui.rect(550, 11, src_w, 24, fill=panel.CARD, border=panel.BORDER_HI)
        ui.text_centered_in(550, 11, src_w, 24, source, src_fg, font=FONT_SANS_BOLD_13)

        # Center Telemetry Strip
        telem_x = 550 + src_w + 12
        if config.view == "spectrum" and fs:
            (lo, hi), _, _ = effective_band(fs, config, passband)
            f0 = lo + (hi - lo) * config.left
            f1 = lo + (hi - lo) * config.right
            rbw_s = panel.fmt_freq(meas["rbw_hz"]) if meas else "--"
            telem = f"{fs / 1e9:g} GS/s  |  CF {(f0 + f1) / 2e6:.1f} MHz  |  SPAN {(f1 - f0) / 1e6:.1f} MHz  |  RBW {rbw_s}"
        elif config.view == "scope" and fs:
            tb_s = panel.fmt_time(config.span / (fs * GRID_HDIVS)) + "/div"
            telem = f"{fs / 1e9:g} GS/s  |  {tb_s}  |  {config.span} pts  |  {panel.CH_NAMES[config.trig_src]} {config.edge.upper()} {config.level:+.2f}"
        elif config.view == "xy" and fs:
            xch, ych = config.xy_pair
            telem = f"{fs / 1e9:g} GS/s  |  XY {panel.CH_NAMES[xch]} vs {panel.CH_NAMES[ych]}  |  {config.span} pts"
        else:
            mode = snap["network"][2].upper() if snap["network"] else "VNA"
            npts = len(snap["network"][0]) if snap["network"] else 0
            telem = f"TWO-PORT VNA  |  {mode}  |  50 Ω  |  {npts} PTS"
        ui.text(
            telem_x, center_y_for_font(0, panel.TOP_H, FONT_MONO_12), telem, panel.TEXT,
            font=FONT_MONO_12, max_w=max(60, 1244 - telem_x),
        )

        # Trigger / Acquisition status pill
        running = config.run_mode == "run" and not config.hold
        trig_status = str(snap["trig_status"])
        st_clr = panel.RUN_CLR if trig_status in ("TRIG", "LIVE") and running else (
            panel.WARN if trig_status in ("AUTO", "WAIT") or config.run_mode == "single" else panel.STOP_CLR
        )
        st_bg = 0x0E271A if st_clr == panel.RUN_CLR else (0x34230A if st_clr == panel.WARN else 0x341316)
        st_lbl = "T'D" if trig_status == "TRIG" else ("STOP" if not running else trig_status)
        ui.rect(1252, 11, 84, 24, fill=st_bg, border=st_clr)
        ui.text_centered_in(1252, 11, 84, 24, st_lbl, st_clr, font=FONT_SANS_BOLD_13)

        # Performance readout
        if dp_fps is not None or dsp_fps is not None:
            fps_s = f"{(dp_fps or 0):2.0f}dp {(dsp_fps or 0):3.0f}dsp"
        else:
            fps_s = f"#{snap['frame']:06d}"
        ui.text(
            1452, center_y_for_font(0, panel.TOP_H, FONT_MONO_12), fps_s, panel.MUTED,
            font=FONT_MONO_12, align="right",
        )

        # --- TIER 2: Bottom Dock & 4-Column Measurement Card (dock bg & divider built into hardware!) ---
        ui.rect(panel.MEAS_X, panel.MEAS_Y, mw, panel.MEAS_H, fill=panel.CARD, border=panel.BORDER)
        col_w = mw // 4
        for col in range(1, 4):
            ui.rect(panel.MEAS_X + col * col_w, panel.MEAS_Y + 10, 1, panel.MEAS_H - 20, fill=panel.BORDER)
        ui.rect(panel.MEAS_X + 12, panel.MEAS_Y + panel.MEAS_H // 2, mw - 24, 1, fill=0x182334)

        # --- TIER 3: Right Contextual Inspector Rail (rail bg & left divider built into hardware!) ---
        if menu_open:
            sections, _ = panel._inspector_sections(config, active_tab, fs=fs, passband=passband)
            for sy, title in sections:
                ui.text(panel.RAIL_X + 14, sy, title, panel.DIM, font=FONT_SANS_12, max_w=panel.RAIL_W - 24)
            if config.view == "network":
                ui.text(panel.RAIL_X + 16, 118, "TWO-PORT VNA MODE", panel.ACCENT, font=FONT_SANS_BOLD_13)
                ui.text(panel.RAIL_X + 16, 142, "50 Ω Reference Impedance", panel.MUTED, font=FONT_SANS_12)
                ui.text(panel.RAIL_X + 16, 164, "Top: Magnitude (dB)", panel.MUTED, font=FONT_SANS_12)
                ui.text(panel.RAIL_X + 16, 184, "Bottom: Phase (deg)", panel.MUTED, font=FONT_SANS_12)
            # Hotkey footer
            ui.rect(panel.RAIL_X + 12, 1000, panel.RAIL_W - 24, 1, fill=panel.BORDER)
            ui.text(panel.RAIL_X + 14, 1010, "Space Run/Stop · S Single · V Mode", panel.DIM, font=FONT_SANS_12, max_w=panel.RAIL_W - 24)
            ui.text(panel.RAIL_X + 14, 1028, "1-4 Ch · M/N Hold · A Avg · W WF", panel.DIM, font=FONT_SANS_12, max_w=panel.RAIL_W - 24)
            ui.text(panel.RAIL_X + 14, 1046, "Tab Panel · H Menu · Wheel Zoom", panel.DIM, font=FONT_SANS_12, max_w=panel.RAIL_W - 24)

        # All pixel-exact softkeys, cards (with 8px gutters!), tabs, steppers & segmented buttons
        keys = panel.softkeys(
            config, views, passband, tab=active_tab, menu_open=menu_open, fs=fs, clipped_flags=clip
        )
        for k in keys:
            self._draw_softkey(ui, k, hovered=(hover_id == k.id))

        # --- Pixel-Exact Axis Ticks, Margin Badges & Subtitles ---
        if config.view == "spectrum" and fs:
            top_db = config.ref_db
            for k in range(GRID_VDIVS + 1):
                gy = plot_y + (plot_h * k) // GRID_VDIVS
                val = top_db - k * config.db_div
                ui.text(plot_x - 8, mid_y_for_font(gy, FONT_MONO_12), f"{val:.0f}", panel.MUTED, font=FONT_MONO_12, align="right")
            ui.text(12, plot_y - 20, "dBFS", panel.MUTED, font=FONT_SANS_BOLD_13)

            (lo, hi), nz, phys = effective_band(fs, config, passband)
            f0_m = (lo + (hi - lo) * config.left) / 1e6
            f1_m = (lo + (hi - lo) * config.right) / 1e6
            tick_y = panel.PLOT_Y + panel.PLOT_H + 6
            for k in range(0, GRID_HDIVS + 1, 2):
                gx = plot_x + (plot_w * k) // GRID_HDIVS
                fv = f0_m + (f1_m - f0_m) * k / GRID_HDIVS
                al = "right" if k == GRID_HDIVS else ("left" if k == 0 else "center")
                ui.text(gx, tick_y, f"{fv:.2f}", panel.MUTED, font=FONT_MONO_12, align=al)
            axis_lbl = (
                f"{'FILTERED RF' if phys else ('ASSUMED NZ' + str(nz) if nz > 1 else 'FOLDED')} MHz   "
                f"CF {(f0_m + f1_m) / 2:.2f} MHz   SPAN {f1_m - f0_m:.2f} MHz"
            )
            ui.text(plot_x + plot_w // 2, tick_y + 18, axis_lbl, panel.DIM, font=FONT_SANS_BOLD_13, align="center")
            if config.waterfall:
                ui.text(
                    plot_x + 4, WF_Y_TOP - 17,
                    f"WATERFALL · {panel.CH_NAMES[config.channel]} ({snap.get('wf_rows', 0)} FRAMES · PL BRAM)",
                    panel.MUTED, font=FONT_SANS_BOLD_13,
                )

        elif config.view == "scope" and fs:
            ag = config.ch_gains[config.channel]
            ao = config.ch_offsets[config.channel]
            vdiv = 0.25 / ag
            top = (GRID_VDIVS / 2 - ao) * vdiv
            for k in range(GRID_VDIVS + 1):
                gy = plot_y + (plot_h * k) // GRID_VDIVS
                val = top - k * vdiv
                ui.text(plot_x - 30, mid_y_for_font(gy, FONT_MONO_12), f"{val:+.2f}", panel.CH_COLORS[config.channel], font=FONT_MONO_12, align="right")
            ui.text(12, plot_y - 20, "FS", panel.CH_COLORS[config.channel], font=FONT_SANS_BOLD_13)

            # Left-edge filled ground badges (`1▸..4▸`), keeping only topmost badge per overlapping row
            enabled = [i for i in range(4) if config.channels[i]] or [config.channel]
            badge_by_y: dict[int, int] = {}
            for i in reversed(enabled):
                g = config.ch_gains[i]
                off = config.ch_offsets[i]
                vd = 0.25 / g
                t_i = (GRID_VDIVS / 2 - off) * vd
                b_i = (-GRID_VDIVS / 2 - off) * vd
                gy = int(round(plot_y + plot_h * max(0.0, min(1.0, (t_i - 0.0) / (t_i - b_i)))))
                # Remove any covered lower-priority badge overlapping within +-12 px
                for prev_y in [py for py in badge_by_y if abs(py - gy) <= 12]:
                    del badge_by_y[prev_y]
                badge_by_y[gy] = i
            for gy, i in badge_by_y.items():
                ui.rect(plot_x - 24, gy - 8, 22, 16, fill=panel.CH_COLORS[i])
                ui.text_centered_in(plot_x - 24, gy - 8, 22, 16, f"{i + 1}▸", 0x05090F, font=FONT_SANS_BOLD_13, pad_x=0)

            # Top trigger H-pos badge (`▼T`)
            trig_u = max(0.0, min(1.0, 0.5 + config.h_pos))
            tx = int(round(plot_x + plot_w * trig_u))
            ui.rect(tx - 12, plot_y - 18, 24, 15, fill=panel.WARN)
            ui.text_centered_in(tx - 12, plot_y - 18, 24, 15, "▼T", 0x05090F, font=FONT_SANS_BOLD_13, pad_x=0)

            # Right-edge trigger level badge (`◂T`)
            tg = config.ch_gains[config.trig_src]
            toff = config.ch_offsets[config.trig_src]
            tvd = 0.25 / tg
            ttop = (GRID_VDIVS / 2 - toff) * tvd
            tbot = (-GRID_VDIVS / 2 - toff) * tvd
            ty = int(round(plot_y + plot_h * max(0.0, min(1.0, (ttop - config.level) / (ttop - tbot)))))
            ui.rect(plot_x + plot_w + 2, ty - 8, 21, 16, fill=panel.WARN)
            ui.text_centered_in(plot_x + plot_w + 2, ty - 8, 21, 16, "◂T", 0x05090F, font=FONT_SANS_BOLD_13, pad_x=0)

            # X ticks in ns relative to trigger
            trig_off = int(round(config.span * trig_u))
            t0_ns = -trig_off * 1e9 / fs
            t1_ns = (config.span - 1 - trig_off) * 1e9 / fs
            for k in range(0, GRID_HDIVS + 1, 2):
                gx = plot_x + (plot_w * k) // GRID_HDIVS
                tv = t0_ns + (t1_ns - t0_ns) * k / GRID_HDIVS
                al = "right" if k == GRID_HDIVS else ("left" if k == 0 else "center")
                ui.text(gx, plot_y + plot_h + 6, f"{tv:+.1f} ns", panel.MUTED, font=FONT_MONO_12, align=al)
            tb_s = panel.fmt_time(config.span / (fs * GRID_HDIVS)) + "/div"
            ui.text(
                plot_x + plot_w // 2, plot_y + plot_h + 24,
                f"TIMEBASE {tb_s}   H-POS {config.h_pos:+.2f}   TRIG {panel.CH_NAMES[config.trig_src]} {config.edge.upper()} {config.level:+.3f} FS",
                panel.DIM, font=FONT_SANS_BOLD_13, align="center",
            )

        elif config.view == "xy":
            xch, ych = config.xy_pair
            ui.text(
                plot_x - 12, mid_y_for_font(plot_y + plot_h // 2, FONT_SANS_BOLD_13),
                f"Y: {panel.CH_NAMES[ych]} ({config.ch_gains[ych]}x)",
                panel.CH_COLORS[ych], font=FONT_SANS_BOLD_13, align="right",
            )
            ui.text(
                plot_x + plot_w // 2, plot_y + plot_h + 10,
                f"X-AXIS: {panel.CH_NAMES[xch]} ({panel.ADC_NAMES[xch]}) · {config.ch_gains[xch]}x",
                panel.CH_COLORS[xch], font=FONT_SANS_BOLD_13, align="center",
            )

        elif config.view == "network":
            for k, lbl in (
                (0, "+10"), (1, "-10"), (2, "-30"), (3, "-50"), (4, "-70/180"),
                (5, "+90"), (6, "0°"), (7, "-90"), (8, "-180"),
            ):
                gy = plot_y + (plot_h * k) // 8
                ui.text(plot_x - 8, mid_y_for_font(gy, FONT_MONO_12), lbl, panel.MUTED, font=FONT_MONO_12, align="right")
            ui.text(12, plot_y - 20, "dB / deg", panel.MUTED, font=FONT_SANS_BOLD_13)
            if snap["network"] is not None:
                freq = snap["network"][0]
                f0, f1 = float(freq[0]), float(freq[-1])
                for k in range(0, GRID_HDIVS + 1, 2):
                    gx = plot_x + (plot_w * k) // GRID_HDIVS
                    fv = (f0 + (f1 - f0) * k / GRID_HDIVS) / 1e6
                    al = "right" if k == GRID_HDIVS else ("left" if k == 0 else "center")
                    ui.text(gx, plot_y + plot_h + 6, f"{fv:.1f} MHz", panel.MUTED, font=FONT_MONO_12, align=al)
                ui.text(
                    plot_x + plot_w // 2, plot_y + plot_h + 24,
                    f"TWO-PORT S-PARAMETERS   {f0 / 1e6:.1f}–{f1 / 1e6:.1f} MHz   50 Ω",
                    panel.DIM, font=FONT_SANS_BOLD_13, align="center",
                )

        # --- Floating Over-Plot Inline Trace Legend Pill (`over_plot = True`) ---
        if legend_items:
            swatch_w = 14
            gap = 12
            widths = [measure_pl_text(lbl, FONT_SANS_BOLD_13) for lbl, _, _ in legend_items]
            total_w = 10 + sum(swatch_w + 6 + lw + gap for lw in widths) - gap + 10
            lx, ly, lh = plot_x + 10, plot_y + 8, 22
            ui.rect(lx, ly, total_w, lh, fill=0x0A111C, border=panel.BORDER_HI, over_plot=True)
            cx = lx + 10
            mid_y = ly + lh // 2
            for (lbl, rgb, kind), lw in zip(legend_items, widths):
                if kind == "solid":
                    ui.rect(cx, mid_y - 1, swatch_w, 2, fill=rgb, over_plot=True)
                elif kind == "dash":
                    ui.rect(cx, mid_y - 1, 5, 2, fill=rgb, over_plot=True)
                    ui.rect(cx + 8, mid_y - 1, 6, 2, fill=rgb, over_plot=True)
                elif kind == "dashdot":
                    ui.rect(cx, mid_y - 1, 7, 2, fill=rgb, over_plot=True)
                    ui.rect(cx + 10, mid_y - 1, 2, 2, fill=rgb, over_plot=True)
                else:
                    for dx in (0, 5, 10):
                        ui.rect(cx + dx, mid_y - 1, 2, 2, fill=rgb, over_plot=True)
                ui.text(cx + swatch_w + 6, center_y_for_font(ly, lh, FONT_SANS_BOLD_13), lbl, rgb, font=FONT_SANS_BOLD_13, over_plot=True)
                cx += swatch_w + 6 + lw + gap

        # Top-right Nyquist / Aliasing badge (`over_plot = True`)
        if warn_rect is not None and warn_txt:
            bx, by, bw, bh = warn_rect
            ui.rect(bx, by, bw, bh, fill=0x161B26, border=0x4A3A14, over_plot=True)
            ui.text_centered_in(bx, by, bw, bh, warn_txt, panel.WARN, font=FONT_SANS_BOLD_13, over_plot=True)

        # Collision-free Peak Callouts M1..M4 (`over_plot = True`)
        for idx_p, (_px, _py, lx, ly, bw, bh, lbl) in enumerate(peak_boxes[:4]):
            is_m1 = idx_p == 0
            ui.rect(
                lx, ly, bw, bh,
                fill=0x0A111C,
                border=(panel.MKR_A_CLR if is_m1 else panel.BORDER_HI),
                over_plot=True,
            )
            ui.text_centered_in(
                lx, ly, bw, bh, lbl,
                panel.MKR_A_CLR if is_m1 else panel.TEXT,
                font=FONT_MONO_12, over_plot=True,
            )

        # Cursor tags X1/X2/Y1/Y2 inside plot (`over_plot = True`)
        if config.cursors and config.view in ("spectrum", "scope"):
            for u, lbl in ((config.cx1, "X1"), (config.cx2, "X2")):
                cx = int(round(plot_x + plot_w * u))
                ui.text(cx + 5, plot_y + plot_h - 20, lbl, panel.CURSOR_CLR, font=FONT_MONO_12, over_plot=True)
            for u, lbl in ((config.cy1, "Y1"), (config.cy2, "Y2")):
                cy = int(round(plot_y + plot_h * u))
                ui.text(plot_x + 8, max(plot_y + 34, cy - 16), lbl, panel.CURSOR_CLR, font=FONT_MONO_12, over_plot=True)

        # Scope ADC Clipped badge (`over_plot = True`)
        if config.view == "scope" and any(clip):
            ui.rect(plot_x + plot_w - 112, plot_y + 8, 102, 22, fill=0x381216, border=panel.STOP_CLR, over_plot=True)
            ui.text_centered_in(
                plot_x + plot_w - 112, plot_y + 8, 102, 22, "ADC CLIPPED",
                panel.STOP_CLR, font=FONT_SANS_BOLD_13, over_plot=True,
            )

        # --- Bottom 2x4 Measurement Strip ---
        cells = []
        if config.view == "spectrum" and meas:
            cells = [
                ("M1 PEAK FREQ", f"{meas['peak_freq_hz'] / 1e6:.3f} MHz", panel.MKR_A_CLR),
                ("M1 LEVEL", f"{meas['peak_db']:.2f} dBFS", panel.MKR_A_CLR),
                ("SFDR", f"{meas['sfdr_dbc']:.1f} dBc", panel.TEXT),
                ("NOISE FLOOR", f"{meas['noise_floor_dbfs_hz']:.1f} dBFS/Hz", panel.TEXT),
                ("CH POWER", f"{meas['channel_power_dbfs']:.2f} dBFS", panel.TEXT),
                ("OBW 99%", panel.fmt_freq(meas["obw_99_hz"]), panel.TEXT),
            ]
            if meas.get("marker_delta"):
                d = meas["marker_delta"]
                cells.append(("MKR Δ(B−A)", f"{panel.fmt_freq(d['df_hz'])} / {d['ddb']:+.1f} dB", panel.MKR_B_CLR))
            elif meas.get("marker_a"):
                ma = meas["marker_a"]
                cells.append(("MARKER A", f"{ma['freq_hz'] / 1e6:.3f}M · {ma['db']:.1f} dB", panel.MKR_A_CLR))
            else:
                cells.append(("RBW / WIN", f"{panel.fmt_freq(meas['rbw_hz'])} · {config.window[:4].upper()}", panel.MUTED))
            if cur_ro:
                cells.append(("CUR Δf / ΔdB", f"{panel.fmt_freq(cur_ro['dx'])} · {cur_ro['dy']:+.1f} dB", panel.CURSOR_CLR))
            else:
                cells.append(("REF / SCALE", f"{config.ref_db:+.0f} dBFS · {config.db_div} dB/div", panel.MUTED))
        elif config.view in ("scope", "xy") and meas:
            cells = [
                ("Vpp", f"{meas['vpp']:.4f} FS", panel.CH_COLORS[config.channel]),
                ("Vrms", f"{meas['vrms']:.4f} FS", panel.TEXT),
                ("FREQUENCY", panel.fmt_freq(meas["freq_hz"]), panel.ACCENT),
                ("PERIOD", panel.fmt_time(meas["period_s"]), panel.TEXT),
                ("Vmin / Vmax", f"{meas['vmin']:+.3f} / {meas['vmax']:+.3f}", panel.TEXT),
                ("DUTY / RISE", (f"{meas['duty_pct']:.1f}% · {panel.fmt_time(meas['rise_s'])}" if meas["duty_pct"] is not None else "--"), panel.TEXT),
                ("SINAD / ENOB", (f"{meas['snr_db']:.1f} dB · {meas['enob']:.2f}b" if meas["snr_db"] is not None else "--"), panel.RUN_CLR),
            ]
            if cur_ro:
                cells.append(("CUR Δt / ΔV", f"{panel.fmt_time(cur_ro['dx'])} · {cur_ro['dy']:+.3f}", panel.CURSOR_CLR))
            else:
                cells.append(("Vmean (DC)", f"{meas['vmean']:+.4f} FS", panel.MUTED))
        elif config.view == "network" and snap["network"]:
            freq, s, _ = snap["network"]
            for i, (out_p, in_p) in enumerate(((0, 0), (1, 0), (0, 1), (1, 1))):
                vals = s[:, out_p, in_p]
                mag = 20.0 * np.log10(np.maximum(np.abs(vals), 1e-10))
                k = int(mag.argmax())
                ph = float(np.angle(vals[k], deg=True))
                cells.append((f"S{out_p + 1}{in_p + 1} PEAK", f"{mag[k]:.2f} dB @ {freq[k] / 1e6:.1f}M", panel.CH_COLORS[i]))
                cells.append((f"S{out_p + 1}{in_p + 1} PHASE", f"{ph:+.1f}°", panel.MUTED))

        for idx, (lbl, val, clr) in enumerate(cells[:8]):
            row = idx // 4
            col = idx % 4
            mx_c = panel.MEAS_X + 14 + col * col_w
            my_c = panel.MEAS_Y + 8 + row * 54
            ui.text(mx_c, my_c, lbl, panel.DIM, font=FONT_SANS_12, max_w=col_w - 22)
            val_font = FONT_BOLD_15 if measure_pl_text(val, FONT_BOLD_15) <= (col_w - 22) else FONT_MONO_12
            ui.text(mx_c, my_c + 18, val, clr, font=val_font, max_w=col_w - 22)

        return ui

    def _emit_ui_diff(self, out_chunks: list[np.ndarray], ui: _UiSceneBuilder) -> None:
        """Emit compact y0-sorted `OP_UI_RECTS` / `OP_UI_TEXT_BUF` / `OP_UI_TEXT_SPANS` only when changed."""
        # Stable sort by y0 ascending (preserves exact parent-before-child Z-order while enabling
        # O(active) per-scanline early-exit in `sscope_display_pl`!)
        rects_sorted = sorted(ui.rects, key=lambda r: (r[0] >> 11) & 0x7FF)
        spans_sorted = sorted(ui.spans, key=lambda s: (s[0] >> 11) & 0x7FF)

        # 1. Rectangles
        n_r = len(rects_sorted)
        r_arr = np.empty(1 + 4 * n_r, dtype=np.uint32)
        r_arr[0] = ((n_r & 0xFFFF) << 16) | OP_UI_RECTS
        for i, (w0, w1, w2, w3) in enumerate(rects_sorted):
            r_arr[1 + 4 * i] = w0
            r_arr[2 + 4 * i] = w1
            r_arr[3 + 4 * i] = w2
            r_arr[4 + 4 * i] = w3
        r_bytes = r_arr.tobytes()
        if r_bytes != self._prev_rects_bytes:
            out_chunks.append(r_arr)
            self._prev_rects_bytes = r_bytes

        # 2. Packed text buffer (4 bytes per u32)
        tb = bytes(ui.text_bytes)
        pad = (-len(tb)) & 3
        if pad:
            tb += b"\x00" * pad
        nw = len(tb) // 4
        if tb != self._prev_text_bytes:
            t_arr = np.empty(1 + nw, dtype=np.uint32)
            t_arr[0] = ((nw & 0xFFFF) << 16) | OP_UI_TEXT_BUF
            if nw > 0:
                t_arr[1:] = np.frombuffer(tb, dtype="<u4")
            out_chunks.append(t_arr)
            self._prev_text_bytes = tb

        # 3. Text spans
        n_s = len(spans_sorted)
        s_arr = np.empty(1 + 2 * n_s, dtype=np.uint32)
        s_arr[0] = ((n_s & 0xFFFF) << 16) | OP_UI_TEXT_SPANS
        for i, (w0, w1) in enumerate(spans_sorted):
            s_arr[1 + 2 * i] = w0
            s_arr[2 + 2 * i] = w1
        s_bytes = s_arr.tobytes()
        if s_bytes != self._prev_spans_bytes:
            out_chunks.append(s_arr)
            self._prev_spans_bytes = s_bytes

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
            pw_full = panel.plot_width(menu_open)
            side = min(pw_full, panel.PLOT_H) & ~1
            plot_x = (panel.PLOT_X + (pw_full - side) // 2) & ~1
            plot_y = panel.PLOT_Y
            plot_w = side
            plot_h = side
        else:
            plot_x = panel.PLOT_X
            plot_y = panel.PLOT_Y
            plot_w = panel.PLOT_W if menu_open else panel.PLOT_W_FULL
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
        legend_items: list[tuple[str, int, str]] = []
        warn_rect: tuple[int, int, int, int] | None = None
        warn_txt: str | None = None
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

                if avg_on:
                    pri_data = avg[i]
                    pri_colors[i] = rgb565(panel.CH_AVG_COLORS[i])
                    pri_thick |= 1 << i
                    legend_items.append((f"{panel.CH_NAMES[i]} AVG", panel.CH_AVG_COLORS[i], "solid"))
                elif config.ch_live[i] and live is not None:
                    pri_data = live[i]
                    pri_colors[i] = rgb565(panel.CH_COLORS[i])
                    legend_items.append((f"{panel.CH_NAMES[i]} LIVE" if multi else panel.CH_NAMES[i], panel.CH_COLORS[i], "solid"))
                else:
                    pri_data = None

                if pri_data is not None:
                    cols = _pack_trace_cols(pri_data, bot_db, top_db, plot_h, MAX_TRACE_COLS,
                                            axis_x=freq, detector="max")
                    trace_cmds.append(np.array([OP_TRACE_PRI | (i << 8) | (MAX_TRACE_COLS << 16)], dtype=np.uint32))
                    trace_cmds.append(cols)
                    pri_mask |= 1 << i

                sec_data = None
                sec_st = SEC_STYLE_DASH
                if config.ch_max_hold[i] and mx is not None:
                    sec_data = mx[i]
                    sec_colors[i] = rgb565(panel.CH_MAX_COLORS[i])
                    sec_st = SEC_STYLE_DASH
                    legend_items.append((f"{panel.CH_NAMES[i]} MAX", panel.CH_MAX_COLORS[i], "dash"))
                elif hold_on:
                    sec_data = hld[i]
                    sec_colors[i] = rgb565(panel.CH_HOLD_COLORS[i])
                    sec_st = SEC_STYLE_DASHDOT
                    legend_items.append((f"{panel.CH_NAMES[i]} REF", panel.CH_HOLD_COLORS[i], "dashdot"))
                elif config.ch_min_hold[i] and mn is not None:
                    sec_data = mn[i]
                    sec_colors[i] = rgb565(panel.CH_MIN_COLORS[i])
                    sec_st = SEC_STYLE_DOT
                    legend_items.append((f"{panel.CH_NAMES[i]} MIN", panel.CH_MIN_COLORS[i], "dot"))
                elif avg_on and config.ch_live[i] and live is not None:
                    sec_data = live[i]
                    sec_colors[i] = rgb565(panel.CH_LIVE_DIM[i])
                    sec_st = SEC_STYLE_SOLID
                    legend_items.append((f"{panel.CH_NAMES[i]} LIVE", panel.CH_LIVE_DIM[i], "solid"))

                if sec_data is not None:
                    det = "min" if sec_st == SEC_STYLE_DOT else "max"
                    cols = _pack_trace_cols(sec_data, bot_db, top_db, plot_h, MAX_TRACE_COLS,
                                            axis_x=freq, detector=det)
                    trace_cmds.append(np.array([OP_TRACE_SEC | (i << 8) | (MAX_TRACE_COLS << 16)], dtype=np.uint32))
                    trace_cmds.append(cols)
                    sec_mask |= 1 << i
                    sec_styles |= (sec_st & 0xF) << (4 * i)

            # Nyquist / Aliasing top-right badge rect
            if snap["fs"]:
                _, nz, phys = effective_band(snap["fs"], config, snap["passband"])
                warn_txt = (
                    f"FILTERED NZ{nz}" if phys else
                    (f"ASSUMED NZ{nz}" if nz > 1 else "FOLDED · ALIASES POSSIBLE")
                )
                ww = measure_pl_text(warn_txt, FONT_SANS_BOLD_13) + 14
                warn_rect = (plot_x + plot_w - ww - 10, plot_y + 8, ww, 22)

            # Hardware 256x128 DPX density plane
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

            # Peak diamonds & collision-free callouts (M1..M4)
            meas = snap.get("measurements")
            if config.peaks_on and meas and meas.get("peaks") and freq is not None and freq.size >= 2:
                f0, f1 = float(freq[0]), float(freq[-1])
                leg_w = 20 + sum(20 + measure_pl_text(lbl, FONT_SANS_BOLD_13) + 12 for lbl, _, _ in legend_items)
                avoid = [(plot_x + 10, plot_y + 8, leg_w, 26)]
                if warn_rect is not None:
                    avoid.append(warn_rect)
                peak_boxes = _place_pl_peak_labels(
                    meas["peaks"], f0, f1 - f0, top_db, bot_db, plot_x, plot_y, plot_w, plot_h, avoid=avoid
                )
                for idx_p, (px, py, *_rest) in enumerate(peak_boxes[:4]):
                    pk_xy[idx_p] = (int(round(px)), int(round(py)))
                    peaks_mask |= 1 << idx_p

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
                    legend_items.append((panel.CH_NAMES[i], panel.CH_COLORS[i], "solid"))
                if config.envelope_mode and s_min is not None and s_max is not None:
                    ecols = _pack_envelope_cols(s_min[i], s_max[i], bot, top, plot_h, SCOPE_COLS)
                    trace_cmds.append(np.array([OP_TRACE_SEC | (i << 8) | (SCOPE_COLS << 16)], dtype=np.uint32))
                    trace_cmds.append(ecols)
                    sec_colors[i] = rgb565(panel.CH_COLORS[i])
                    sec_mask |= 1 << i
                    sec_styles |= (SEC_STYLE_ENVELOPE & 0xF) << (4 * i)
                    if i == config.channel:
                        legend_items.append((f"{panel.CH_NAMES[i]} ENV", panel.CH_MAX_COLORS[i], "dash"))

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
                legend_items.append((f"MATH ({config.math.upper()})", panel.MATH_CLR, "solid"))

            dpo = snap.get("pl_dpo")
            if dpo is not None and dpo.shape == (512, 128) and np.any(dpo):
                dens_en = True
                dens_kind = DENS_DPO_512X128
                dens_cmap = 1
                raw_w = np.ascontiguousarray(dpo, dtype=np.uint8).reshape(-1).view(np.uint32)
                dens_cmd = np.concatenate([
                    np.array([OP_DENSITY | (DENS_DPO_512X128 << 8) | (raw_w.size << 16)], dtype=np.uint32),
                    raw_w,
                ])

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
            legend_items.append((f"X:{panel.CH_NAMES[xch]}", panel.CH_COLORS[xch], "solid"))
            legend_items.append((f"Y:{panel.CH_NAMES[ych]}", panel.CH_COLORS[ych], "solid"))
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
                    mag_cols = _pack_trace_cols(gain, -70.0, 10.0, plot_h, MAX_TRACE_COLS,
                                                axis_x=freq, y_offset=0, pane_h=half_h - 1)
                    trace_cmds.append(np.array([OP_TRACE_PRI | (i << 8) | (MAX_TRACE_COLS << 16)], dtype=np.uint32))
                    trace_cmds.append(mag_cols)
                    pri_mask |= 1 << i
                    pri_thick |= 1 << i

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
                    legend_items.append((s_labels[i], panel.CH_COLORS[i], "solid"))

        # --- Build & incrementally diff pixel-exact SGL 2D UI scene ---
        ui = self._build_ui_scene(
            snap, views=views, hover_id=hover_id, tx_enabled=tx_enabled,
            tab=tab, menu_open=menu_open, dp_fps=dp_fps, dsp_fps=dsp_fps,
            plot_x=plot_x, plot_y=plot_y, plot_w=plot_w, plot_h=plot_h,
            peak_boxes=peak_boxes, legend_items=legend_items,
            warn_rect=warn_rect, warn_txt=warn_txt,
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

        trace_key = (id(snap), snap["frame"], config, menu_open, view_mode)
        emit_traces = trace_key != self._prev_trace_key
        if emit_traces:
            self._prev_trace_key = trace_key

        stream_parts: list[np.ndarray] = [hdr]
        self._emit_ui_diff(stream_parts, ui)
        if emit_traces:
            stream_parts.extend(trace_cmds)
            if dens_cmd is not None:
                stream_parts.append(dens_cmd)
        stream_parts.extend(chunks)
        stream_parts.append(np.array([OP_RENDER], dtype=np.uint32))
        return np.concatenate(stream_parts)
