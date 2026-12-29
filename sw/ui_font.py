# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
"""Open-source TrueType/OpenType glyph atlas for host `--demo` & `/frame.png` rendering."""

from functools import lru_cache
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from canvas_sw import blit_alpha, blit_waterfall_u8, rgb565


_FONT_CANDIDATES = {
    "sans": (
        "/usr/share/fonts/truetype/lato/Lato-Regular.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
        "/usr/share/fonts/opentype/urw-base35/NimbusSans-Regular.otf",
    ),
    "sans_bold": (
        "/usr/share/fonts/truetype/lato/Lato-Semibold.ttf",
        "/usr/share/fonts/truetype/lato/Lato-Bold.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf",
        "/usr/share/fonts/opentype/urw-base35/NimbusSans-Bold.otf",
    ),
    "mono": (
        "/usr/share/fonts/opentype/urw-base35/NimbusMonoPS-Regular.otf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationMono-Regular.ttf",
        "/usr/share/fonts/truetype/lato/Lato-Regular.ttf",
    ),
    "mono_bold": (
        "/usr/share/fonts/opentype/urw-base35/NimbusMonoPS-Bold.otf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationMono-Bold.ttf",
        "/usr/share/fonts/truetype/lato/Lato-Bold.ttf",
    ),
}

_GLYPH_CHARS = "".join(chr(c) for c in range(32, 127)) + "Δμ±Ω°×·—–▲▼◀▶▸◂•−"


@lru_cache(maxsize=8)
def resolve_font_path(style):
    """Locate an installed open-source TTF/OTF font for the requested style."""
    for candidate in _FONT_CANDIDATES.get(style, ()):
        if Path(candidate).is_file():
            return candidate
    root = Path("/usr/share/fonts")
    if root.is_dir():
        want_mono = style.startswith("mono")
        want_bold = style.endswith("bold")
        found = sorted(list(root.rglob("*.ttf")) + list(root.rglob("*.otf")))
        for p in found:
            name = p.name.lower()
            if want_mono and "mono" not in name:
                continue
            if want_bold and not ("bold" in name or "semibold" in name):
                continue
            return str(p)
        if found:
            return str(found[0])
    return None


class _GlyphAtlas:
    """Pre-rasterized alpha glyph table for one (style, pixel_size) font."""

    def __init__(self, style, size):
        path = resolve_font_path(style)
        self.path = path
        self.style = style
        self.size = int(size)
        if path is not None:
            self.font = ImageFont.truetype(path, self.size)
            ascent, descent = self.font.getmetrics()
            self.line_h = max(self.size, ascent + descent + 1)
        else:
            self.font = ImageFont.load_default()
            self.line_h = max(12, self.size)
        self.glyphs = {}
        for ch in _GLYPH_CHARS:
            self._add_glyph(ch)

    def _add_glyph(self, ch):
        adv = max(1, int(round(self.font.getlength(ch))))
        im = Image.new("L", (adv + 4, self.line_h + 2), 0)
        ImageDraw.Draw(im).text((0, 0), ch, fill=255, font=self.font)
        arr = np.ascontiguousarray(np.asarray(im, dtype=np.uint8))
        self.glyphs[ch] = (arr, adv)
        return arr, adv

    def get(self, ch):
        entry = self.glyphs.get(ch)
        return entry if entry is not None else self._add_glyph(ch)


@lru_cache(maxsize=32)
def _atlas(style, size):
    return _GlyphAtlas(style, size)


@lru_cache(maxsize=2048)
def _string_mask(style, size, text):
    atlas = _atlas(style, size)
    if not text:
        return None, 0, atlas.line_h
    entries = [atlas.get(ch) for ch in text]
    total_adv = sum(adv for _, adv in entries)
    mask = np.zeros((atlas.line_h + 2, total_adv + 4), dtype=np.uint8)
    cx = 0
    for arr, adv in entries:
        gh, gw = arr.shape
        np.maximum(mask[:gh, cx:cx + gw], arr, out=mask[:gh, cx:cx + gw])
        cx += adv
    nz_cols = np.flatnonzero(mask.any(axis=0))
    if not nz_cols.size:
        return None, total_adv, atlas.line_h
    trimmed = np.ascontiguousarray(mask[:, :int(nz_cols[-1]) + 1])
    return trimmed, total_adv, atlas.line_h


def measure_text(text, style="sans", size=14):
    """Return (width_px, height_px) of rendered text."""
    _, adv, line_h = _string_mask(style, int(size), str(text))
    return adv, line_h


def draw_text(frame, x, y, text, rgb, *, style="sans", size=14, align="left"):
    """Alpha-blend anti-aliased TTF text directly into an RGB565 frame via native Rust."""
    text = str(text)
    if not text:
        return
    mask, adv, _ = _string_mask(style, int(size), text)
    if mask is None:
        return
    xi = int(round(x))
    yi = int(round(y))
    if align == "right":
        xi -= adv
    elif align == "center":
        xi -= adv // 2
    blit_alpha(frame, xi, yi, mask, rgb)


@lru_cache(maxsize=1)
def waterfall_lut_rgb565():
    """256-entry perceptually crisp dark-benchtop spectrogram LUT in RGB565."""
    stops = np.array([
        [0.00,   6,  10,  18],
        [0.18,  12,  28,  72],
        [0.36,  12,  92, 148],
        [0.54,  24, 178, 162],
        [0.72, 168, 224,  68],
        [0.88, 250, 164,  32],
        [1.00, 255,  78,  84],
    ], dtype=np.float64)
    t = np.linspace(0.0, 1.0, 256)
    r = np.interp(t, stops[:, 0], stops[:, 1]).astype(np.uint16)
    g = np.interp(t, stops[:, 0], stops[:, 2]).astype(np.uint16)
    b = np.interp(t, stops[:, 0], stops[:, 3]).astype(np.uint16)
    return np.ascontiguousarray(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3))


def rgb565_from_rgb888(rgb):
    return rgb565(rgb)


def blit_waterfall(frame, wf_buf, wf_rows, x, y, w, h, bottom_db, top_db):
    """Map float32 dBFS waterfall ring buffer into RGB565 screen rect via native Rust LUT."""
    if wf_buf is None or w <= 0 or h <= 0:
        return
    span = max(top_db - bottom_db, 1.0)
    q = np.clip((wf_buf - bottom_db) * (255.0 / span), 0.0, 255.0).astype(np.uint8)
    blit_waterfall_u8(frame, x, y, w, h, np.ascontiguousarray(q), wf_rows, waterfall_lut_rgb565())
