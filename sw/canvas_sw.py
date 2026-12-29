# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
"""Pure-Python / NumPy / Pillow RGB565 2D software canvas for offline `--demo` & `/frame.png`.

On AMD RFSoC 4x2 hardware (`--pl-bit`), 1080p60 DisplayPort rendering runs entirely in
FPGA programmable logic via `sscope_display_pl` (`sw/pl_display.py`) with 0% ARM pixel
rendering. This lightweight module provides the zero-build-step host fallback for synthetic
`--demo` sessions and on-demand HTTP `/frame.png` snapshots.
"""

import numpy as np


_CURSOR_ROWS = (
    "#               ",
    "##              ",
    "#@#             ",
    "#@@#            ",
    "#@@@#           ",
    "#@@@@#          ",
    "#@@@@@#         ",
    "#@@@@@@#        ",
    "#@@@@@@@#       ",
    "#@@@@@@@@#      ",
    "#@@@@@@@@@#     ",
    "#@@@@@@@@@@#    ",
    "#@@@@@@@@@@@#   ",
    "#@@@@@@######   ",
    "#@@@#@@#        ",
    "#@@# #@@#       ",
    "#@#  #@@#       ",
    "##    #@@#      ",
    "#     #@@#      ",
    "       #@@#     ",
    "       #@@#     ",
    "        ##      ",
)

_CURSOR_MASK = np.array(
    [[2 if ch == "@" else (1 if ch == "#" else 0) for ch in row] for row in _CURSOR_ROWS],
    dtype=np.uint8,
)


def rgb565(rgb):
    return (((int(rgb) >> 19) & 0x1F) << 11) | (((int(rgb) >> 10) & 0x3F) << 5) | ((int(rgb) >> 3) & 0x1F)


def fill_rect(dst, x, y, w, h, rgb):
    """Fill a clipped rectangle directly in a contiguous RGB565 uint16 buffer."""
    fh, fw = dst.shape
    x0, y0 = max(0, int(x)), max(0, int(y))
    x1, y1 = min(fw, int(x) + int(w)), min(fh, int(y) + int(h))
    if x0 < x1 and y0 < y1:
        dst[y0:y1, x0:x1] = rgb565(rgb)


def blit_rect(dst, src, x, y, w, h):
    """Copy (x, y, w, h) between same-size RGB565 uint16 buffers."""
    fh, fw = dst.shape
    x0, y0 = max(0, int(x)), max(0, int(y))
    x1, y1 = min(fw, int(x) + int(w)), min(fh, int(y) + int(h))
    if x0 < x1 and y0 < y1:
        dst[y0:y1, x0:x1] = src[y0:y1, x0:x1]


def blit_alpha(dst, x, y, mask_u8, rgb):
    """Alpha-blend an 8-bit glyph mask onto an RGB565 uint16 buffer."""
    mh, mw = mask_u8.shape
    fh, fw = dst.shape
    xi, yi = int(x), int(y)
    x0, y0 = max(0, xi), max(0, yi)
    x1, y1 = min(fw, xi + mw), min(fh, yi + mh)
    if x0 >= x1 or y0 >= y1:
        return
    m = mask_u8[y0 - yi : y1 - yi, x0 - xi : x1 - xi]
    nz = m > 0
    if not np.any(nz):
        return
    roi = dst[y0:y1, x0:x1]
    d = roi[nz].astype(np.int32)
    a = (m[nz].astype(np.int32) + 1) >> 3
    r5, g6, b5 = (int(rgb) >> 19) & 0x1F, (int(rgb) >> 10) & 0x3F, (int(rgb) >> 3) & 0x1F
    dr, dg, db = (d >> 11) & 0x1F, (d >> 5) & 0x3F, d & 0x1F
    roi[nz] = (
        ((dr + (((r5 - dr) * a) >> 5)) << 11)
        | ((dg + (((g6 - dg) * a) >> 5)) << 5)
        | (db + (((b5 - db) * a) >> 5))
    ).astype(np.uint16)


def blit_waterfall_u8(dst, x, y, w, h, wf_u8, wf_rows, lut_u16):
    """Scaled LUT blit of uint8 waterfall buffer directly into RGB565 dst."""
    if w <= 0 or h <= 0 or wf_u8.size == 0:
        return
    src_rows, src_cols = wf_u8.shape
    row_idx = (np.arange(h) * src_rows) // h
    col_idx = (np.arange(w) * src_cols) // w
    grid = wf_u8[row_idx][:, col_idx]
    if wf_rows < src_rows:
        grid = grid.copy()
        grid[row_idx >= wf_rows] = 0
    dst[y : y + h, x : x + w] = lut_u16[grid]


def fill_band(dst, x, y_top, y_bot, rgb, alpha32=8):
    """Translucent vertical band fill for Scope min/max persistence shading."""
    if len(y_top) == 0:
        return
    yt = np.ascontiguousarray(y_top, dtype=np.int32)
    yb = np.ascontiguousarray(y_bot, dtype=np.int32)
    fh, fw = dst.shape
    a = min(32, max(0, int(alpha32)))
    if a == 0:
        return
    c565 = rgb565(rgb)
    r5, g6, b5 = (c565 >> 11) & 0x1F, (c565 >> 5) & 0x3F, c565 & 0x1F
    x0 = int(x)
    for i in range(yt.size):
        px = x0 + i
        if 0 <= px < fw:
            y0 = max(0, int(min(yt[i], yb[i])))
            y1 = min(fh, int(max(yt[i], yb[i])) + 1)
            if y0 < y1:
                col = dst[y0:y1, px].astype(np.int32)
                dr, dg, db = (col >> 11) & 0x1F, (col >> 5) & 0x3F, col & 0x1F
                dst[y0:y1, px] = (
                    ((dr + (((r5 - dr) * a) >> 5)) << 11)
                    | ((dg + (((g6 - dg) * a) >> 5)) << 5)
                    | (db + (((b5 - db) * a) >> 5))
                ).astype(np.uint16)


def draw_cursor(dst, mx, my):
    """Stamp crisp 16x22 outlined pointer directly into RGB565 dst."""
    fh, fw = dst.shape
    xi, yi = int(mx), int(my)
    x0, y0 = max(0, xi), max(0, yi)
    x1, y1 = min(fw, xi + 16), min(fh, yi + 22)
    if x0 >= x1 or y0 >= y1:
        return
    sub = _CURSOR_MASK[y0 - yi : y1 - yi, x0 - xi : x1 - xi]
    roi = dst[y0:y1, x0:x1]
    roi[sub == 1] = 0x0000
    roi[sub == 2] = 0xFFFF


class Canvas:
    """Pure-NumPy RGB565 software canvas for host `--demo` and `/frame.png`."""

    def __init__(self, width=1920, height=1080):
        width, height = int(width), int(height)
        if not (0 < width <= 3071 and 0 < height <= 3071):
            raise ValueError("canvas exceeds supported screen coordinates")
        self._shape = (height, width)
        self._buf = np.zeros(self._shape, dtype=np.uint16)

    def clear(self, rgb):
        self._buf.fill(rgb565(rgb))

    def rect(self, x, y, w, h, rgb):
        fill_rect(self._buf, x, y, w, h, rgb)

    def text(self, x, y, string, rgb, scale=2):
        if int(scale) <= 0:
            raise ValueError("expected a positive text scale")
        from ui_font import draw_text
        draw_text(self._buf, x, y, string.upper(), rgb, style="mono", size=max(8, int(scale) * 7))

    def line(self, x0, y0, x1, y1, rgb, width=1):
        self.path((x0, x1), (y0, y1), rgb, width)

    def path(self, x, y, rgb, width=1):
        """Stroke a polyline in one call. Nonfinite samples break the path."""
        xs = np.require(x, dtype=np.float32, requirements=["C", "A"])
        ys = np.require(y, dtype=np.float32, requirements=["C", "A"])
        if xs.ndim != 1 or xs.shape != ys.shape:
            raise ValueError("expected two equally sized one-dimensional arrays")
        if width <= 0 or not np.isfinite(width):
            raise ValueError("expected a positive finite width")
        if xs.size < 2:
            return
        c565 = rgb565(rgb)
        fh, fw = self._shape
        r = max(0, int(round(width * 0.5)) - 1)

        # Vectorized segment rasterization (fast for 1536-pt polylines without native C/Rust)
        x0s, y0s = xs[:-1], ys[:-1]
        x1s, y1s = xs[1:], ys[1:]
        ok = np.isfinite(x0s) & np.isfinite(y0s) & np.isfinite(x1s) & np.isfinite(y1s)
        if not np.any(ok):
            return
        x0s, y0s, x1s, y1s = x0s[ok], y0s[ok], x1s[ok], y1s[ok]
        dx = np.abs(x1s - x0s)
        dy = np.abs(y1s - y0s)
        steps = np.maximum(1, np.ceil(np.maximum(dx, dy)).astype(np.int32))
        total = int(np.sum(steps)) + 1
        # Sample along every segment in one flat NumPy pass
        seg_ids = np.repeat(np.arange(x0s.size, dtype=np.int32), steps)
        starts = np.empty(x0s.size, dtype=np.int32)
        starts[0] = 0
        if x0s.size > 1:
            starts[1:] = np.cumsum(steps[:-1])
        local = np.arange(seg_ids.size, dtype=np.int32) - np.repeat(starts, steps)
        t = local.astype(np.float32) / np.repeat(steps.astype(np.float32), steps)
        px = np.rint(x0s[seg_ids] + (x1s[seg_ids] - x0s[seg_ids]) * t).astype(np.int32)
        py = np.rint(y0s[seg_ids] + (y1s[seg_ids] - y0s[seg_ids]) * t).astype(np.int32)
        # Include final segment endpoints
        px = np.concatenate([px, np.rint(x1s[-1:]).astype(np.int32)])
        py = np.concatenate([py, np.rint(y1s[-1:]).astype(np.int32)])
        if r == 0:
            m = (px >= 0) & (px < fw) & (py >= 0) & (py < fh)
            self._buf[py[m], px[m]] = c565
        else:
            for oy in range(-r, r + 1):
                for ox in range(-r, r + 1):
                    qx, qy = px + ox, py + oy
                    m = (qx >= 0) & (qx < fw) & (qy >= 0) & (qy < fh)
                    self._buf[qy[m], qx[m]] = c565

    def pixels(self):
        return self._buf.copy()

    def pixels_into(self, dst, dst_x, dst_y, rw=None, rh=None):
        w = self._shape[1] if rw is None else int(rw)
        h = self._shape[0] if rh is None else int(rh)
        dst[int(dst_y) : int(dst_y) + h, int(dst_x) : int(dst_x) + w] = self._buf[:h, :w]
