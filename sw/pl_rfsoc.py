# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
"""Host PL driver for standalone Siderix-compiled `sscope_rfsoc4x2` bitstream.

Drives the four Siderix-compiled PL engines on RealDigital RFSoC 4x2:
  - `sscope_spec_pl`    : 16K real SDF FFT + 1536-col Live/Max/Min/Avg/Hold + 256x128 DPX
  - `sscope_scope_pl`   : 16-sample/beat HW trigger + 512-col envelope + 512x128 DPO + 1-pass meas
  - `sscope_vna_pl`     : Hardware-TX-interlocked stepped-CW 2T2R VNA (CORDIC NCO + 4-ch I/Q)
  - `sscope_display_pl` : 2-px/cycle II=1 1920x1080 RGB565 benchtop display engine -> HP2 DDR4
  - `raw_dma`           : Simultaneous 4-channel 16,384-sample MTS-coherent raw burst capture

Hardware Safety Invariant:
  Both RF-DACs default to hard zero at reset/boot via TWO independent hardware interlocks:
    1. `ctrl_gpio[31]` (`tx_arm`) = 0 -> `sscope_dac_tx_gate` forces `s20_axis` & `s00_axis` to 0.
    2. `sscope_vna_pl` requires BOTH `tx_enable == 1` AND magic `0x564E_4154` ("VNAT").
  Transmit methods strictly raise `PermissionError` unless `allow_tx=True` is passed explicitly.
"""

from numbers import Integral
from pathlib import Path
import time

import numpy as np

from measure import effective_band
from rfsoc import require_sync

# AXI-Lite Register Map (matches `scripts/create_bd.tcl`)
ADDR_RFDC       = 0xA000_0000
ADDR_CLK_WIZ    = 0xA004_0000
ADDR_CTRL_GPIO  = 0xA005_0000
ADDR_SPEC_CFG0  = 0xA006_0000
ADDR_SPEC_CFG1  = 0xA007_0000
ADDR_SCOPE_CFG0 = 0xA008_0000
ADDR_SCOPE_CFG1 = 0xA009_0000
ADDR_SPEC_DMA   = 0xA00A_0000
ADDR_SCOPE_DMA  = 0xA00B_0000
ADDR_VNA_DMA    = 0xA00C_0000
ADDR_RAW_DMA    = 0xA00D_0000
ADDR_DISP_DMA   = 0xA00E_0000

# `sscope_display_pl` constants (matches `rtl/core/sscope_display_pl.v`)
DISP_DONE_MAGIC_HI = 0x4450
DISP_CMD_MAX_WORDS = 65536  # 256 KiB reusable CMA command buffer

# AXI-GPIO offsets
GPIO_CH1_DATA = 0x00
GPIO_CH2_DATA = 0x08

# `ctrl_gpio` CH1 control bits (matches `sscope_rf_bridge.v`)
CTRL_DMA_INJECT     = 1 << 0
CTRL_SPEC_FREE_RUN  = 1 << 1
CTRL_SCOPE_FREE_RUN = 1 << 2
CTRL_RAW_REQ_TOG    = 1 << 3
CTRL_SPEC_EMIT_TOG  = 1 << 4
CTRL_SCOPE_EMIT_TOG = 1 << 5
CTRL_SCOPE_CH_SHIFT = 6
CTRL_TX_ARM         = 1 << 31

# `sscope_spec_pl` constants (matches `rtl/core/sscope_spec_pl.v`)
SPEC_MAGIC          = 0x5350_4543
SPEC_FFT_N          = 16384
SPEC_BINS           = 8193
SPEC_COLS           = 1536
SPEC_DPX_W          = 256
SPEC_DPX_H          = 128
SPEC_DPX_WORDS      = SPEC_DPX_W * (SPEC_DPX_H // 4)  # 8,192 u32
SPEC_TRACE_WORDS    = 16 + 3 * SPEC_COLS              # 4,624 u32
SPEC_FULL_WORDS     = SPEC_TRACE_WORDS + SPEC_DPX_WORDS

SPEC_FLAG_RESET_CH     = 1 << 8
SPEC_FLAG_FREEZE_LATCH = 1 << 9
SPEC_FLAG_EMIT_TRACE   = 1 << 10
SPEC_FLAG_EMIT_DPX     = 1 << 11
SPEC_FLAG_DPX_CLEAR    = 1 << 12
SPEC_FLAG_DPX_DECAY    = 1 << 13

WIN_MAP = {
    "hann": 0,
    "blackman_harris": 1,
    "flat_top": 2,
    "kaiser": 3,
    "rect": 4,
}

# `sscope_scope_pl` constants (matches `rtl/core/sscope_scope_pl.v`)
SCOPE_MAGIC       = 0x5343_4F50
SCOPE_COLS        = 512
SCOPE_DPO_H       = 128
SCOPE_DPO_WORDS   = SCOPE_COLS * (SCOPE_DPO_H // 4)   # 16,384 u32
SCOPE_TRACE_WORDS = 12 + 2 * SCOPE_COLS               # 1,036 u32
SCOPE_FULL_WORDS  = SCOPE_TRACE_WORDS + SCOPE_DPO_WORDS

EDGE_MAP = {"rising": 0, "falling": 1, "either": 2, "free": 3}
TRIG_STATUS_NAMES = {0: "FREE", 1: "TRIG", 2: "AUTO", 3: "WAIT"}

# `sscope_vna_pl` constants (matches `rtl/core/sscope_vna_pl.v`)
VNA_TX_UNLOCK_MAGIC = 0x564E_4154
VNA_IQ_WORDS        = 17
VNA_FS_HZ           = 204_800_000.0  # Exact 4.9152 GS/s / 24 coherent rate


def _i16(u):
    u = int(u) & 0xFFFF
    return u - 0x10000 if (u & 0x8000) else u


def _i64_from_u32_pair(lo, hi):
    v = (int(lo) & 0xFFFF_FFFF) | ((int(hi) & 0xFFFF_FFFF) << 32)
    return v - (1 << 64) if (v & (1 << 63)) else v


def _u64_from_u32_pair(lo, hi):
    return (int(lo) & 0xFFFF_FFFF) | ((int(hi) & 0xFFFF_FFFF) << 32)


def _avg_count_to_shift(avg_count):
    n = max(1, int(avg_count))
    if n <= 1:
        return 0
    return min(7, int(np.clip(round(np.log2(n)), 1, 7)))


def encode_spec_cfg(
    *,
    channel=0,
    window="hann",
    bin_start=0,
    bin_stop=SPEC_BINS - 1,
    avg_count=1,
    ref_db=0.0,
    bottom_db=-100.0,
    reset_ch=False,
    freeze_latch=False,
    emit_trace=True,
    emit_dpx=False,
    dpx_clear=False,
    dpx_decay=False,
    dpx_decay_sh=3,
):
    """Pack `(w0, w1, w2, w3)` header words matching `sscope_spec_pl`."""
    ch = int(channel) & 3
    win_sel = WIN_MAP.get(window, 0) & 7
    avg_sh = _avg_count_to_shift(avg_count) & 7
    bs = max(0, min(SPEC_BINS - 1, int(bin_start)))
    be = max(bs, min(SPEC_BINS - 1, int(bin_stop)))
    vis = max(1, be - bs + 1)
    col_step_q16 = int((SPEC_COLS << 16) // vis)

    top_q4 = int(round(float(ref_db) * 16.0))
    span_db = max(5.0, float(ref_db) - float(bottom_db))
    inv_span_q12 = max(1, min(65535, int(round((127.0 / (span_db * 16.0)) * 4096.0))))

    w0 = win_sel | (ch << 3) | (avg_sh << 5) | ((int(dpx_decay_sh) & 7) << 14)
    if reset_ch:
        w0 |= SPEC_FLAG_RESET_CH
    if freeze_latch:
        w0 |= SPEC_FLAG_FREEZE_LATCH
    if emit_trace:
        w0 |= SPEC_FLAG_EMIT_TRACE
    if emit_dpx:
        w0 |= SPEC_FLAG_EMIT_DPX
    if dpx_clear:
        w0 |= SPEC_FLAG_DPX_CLEAR
    if dpx_decay:
        w0 |= SPEC_FLAG_DPX_DECAY

    w1 = (bs & 0xFFFF) | ((be & 0xFFFF) << 16)
    w2 = col_step_q16 & 0xFFFF_FFFF
    w3 = (top_q4 & 0xFFFF) | ((inv_span_q12 & 0xFFFF) << 16)
    return (w0 & 0xFFFF_FFFF, w1 & 0xFFFF_FFFF, w2 & 0xFFFF_FFFF, w3 & 0xFFFF_FFFF)


def decode_spec_packet(words, fs, *, nz=1, passband=None):
    """Decode `sscope_spec_pl` 32-bit DMA packet into `float32` traces, peaks & DPX."""
    w = np.asarray(words, dtype=np.uint32)
    if w.size < SPEC_TRACE_WORDS:
        raise ValueError(f"short spec packet: {w.size} < {SPEC_TRACE_WORDS}")
    magic = int(w[0])
    if magic != SPEC_MAGIC:
        raise ValueError(f"bad spec packet magic 0x{magic:08x} (expected 0x{SPEC_MAGIC:08x})")

    ch = int(w[1]) & 3
    sweeps = int(w[2])
    w1 = int(w[3])
    bin_start = w1 & 0xFFFF
    bin_stop = (w1 >> 16) & 0xFFFF
    has_dpx = bool(int(w[15]) & (1 << 16))
    ncols = int(w[15]) & 0xFFFF
    if ncols != SPEC_COLS:
        raise ValueError(f"unexpected spec cols {ncols} != {SPEC_COLS}")

    # Exact frequency axis across visible bins [bin_start..bin_stop] mapped into Nyquist zone
    df = float(fs) / float(SPEC_FFT_N)
    nyq = 0.5 * float(fs)
    z = max(1, int(nz))
    # Map bin k -> real RF frequency in Nyquist zone z
    def _bin_to_hz(k):
        f_bb = float(k) * df
        if z % 2 == 1:
            return (z - 1) * nyq + f_bb
        return z * nyq - f_bb

    col_bins = np.linspace(bin_start, bin_stop, SPEC_COLS, dtype=np.float64)
    if z % 2 == 1:
        freq_hz = ((z - 1) * nyq + col_bins * df).astype(np.float64)
    else:
        freq_hz = (z * nyq - col_bins * df).astype(np.float64)

    peaks = []
    for p in range(4):
        pbin = int(np.int32(w[4 + 2 * p]))
        pdb_q4 = int(np.int32(w[5 + 2 * p]))
        if pdb_q4 > -2400:
            peaks.append({
                "bin": pbin,
                "freq_hz": _bin_to_hz(pbin),
                "db": pdb_q4 / 16.0,
            })

    db_sum_q4 = _i64_from_u32_pair(w[12], w[13])
    vis_cnt = max(1, int(w[14]))
    mean_db = (db_sum_q4 / 16.0) / float(vis_cnt)

    # Unpack 1536 packed 16-bit Q11.4 trace columns
    p0 = w[16 : 16 + SPEC_COLS]
    p1 = w[16 + SPEC_COLS : 16 + 2 * SPEC_COLS]
    p2 = w[16 + 2 * SPEC_COLS : 16 + 3 * SPEC_COLS]

    live_db = (p0 & 0xFFFF).astype(np.uint16).view(np.int16).astype(np.float32) * np.float32(1.0 / 16.0)
    max_db  = (p0 >> 16).astype(np.uint16).view(np.int16).astype(np.float32) * np.float32(1.0 / 16.0)
    min_db  = (p1 & 0xFFFF).astype(np.uint16).view(np.int16).astype(np.float32) * np.float32(1.0 / 16.0)
    avg_db  = (p1 >> 16).astype(np.uint16).view(np.int16).astype(np.float32) * np.float32(1.0 / 16.0)
    hold_db = (p2 & 0xFFFF).astype(np.uint16).view(np.int16).astype(np.float32) * np.float32(1.0 / 16.0)

    # Even Nyquist zones mirror bin order so increasing frequency runs left->right
    if z % 2 == 0:
        freq_hz = freq_hz[::-1].copy()
        live_db = live_db[::-1].copy()
        max_db = max_db[::-1].copy()
        min_db = min_db[::-1].copy()
        avg_db = avg_db[::-1].copy()
        hold_db = hold_db[::-1].copy()

    dpx = None
    if has_dpx and w.size >= SPEC_FULL_WORDS:
        raw_dpx = w[SPEC_TRACE_WORDS : SPEC_FULL_WORDS].view(np.uint8)
        dpx = raw_dpx.reshape(SPEC_DPX_W, SPEC_DPX_H).copy()
        if z % 2 == 0:
            dpx = dpx[::-1, :].copy()

    return {
        "magic": magic,
        "ch": ch,
        "sweeps": sweeps,
        "bin_start": bin_start,
        "bin_stop": bin_stop,
        "freq_hz": freq_hz,
        "live_db": live_db,
        "max_db": max_db,
        "min_db": min_db,
        "avg_db": avg_db,
        "hold_db": hold_db,
        "peaks": peaks,
        "mean_db": mean_db,
        "dpx": dpx,
    }


def encode_scope_cfg(
    *,
    edge="rising",
    level=0.0,
    holdoff=0,
    span=1024,
    h_pos=0.0,
    normal_mode=False,
    force=False,
    reset_persist=False,
    emit_frame=True,
    emit_dpo=False,
    dpo_decay_sh=2,
    gain=1,
    offset_div=0.0,
    num_in_beats=512,
):
    """Pack `(w0, w1, w2, w3)` config words matching `sscope_scope_pl`."""
    e = EDGE_MAP.get(edge, 0) & 3
    gain_sh = max(0, min(7, int(round(np.log2(max(1, int(gain)))))))
    w0 = (
        e
        | ((1 if force else 0) << 2)
        | ((1 if reset_persist else 0) << 3)
        | ((1 if emit_frame else 0) << 4)
        | ((1 if emit_dpo else 0) << 5)
        | ((int(dpo_decay_sh) & 7) << 6)
        | ((gain_sh & 7) << 9)
        | ((1 if normal_mode else 0) << 12)
    )
    lvl_i16 = max(-32768, min(32767, int(round(float(level) * 32768.0))))
    holdoff_beats = max(0, min(65535, int(holdoff) >> 4))
    w1 = (lvl_i16 & 0xFFFF) | ((holdoff_beats & 0xFFFF) << 16)

    # Clamp span to power-of-2 in [64..8192]
    sp_pow = int(np.clip(round(np.log2(max(64, min(8192, int(span))))), 6, 13))
    sp = 1 << sp_pow
    pre = max(0, min(sp - 1, int(round(sp * (0.5 + float(h_pos))))))
    w2 = (sp & 0xFFFF) | ((pre & 0xFFFF) << 16)

    offset_px = max(-128, min(127, int(round(float(offset_div) * 16.0))))
    w3 = (max(1, min(512, int(num_in_beats))) & 0xFFFF) | ((offset_px & 0xFFFF) << 16)
    return (w0 & 0xFFFF_FFFF, w1 & 0xFFFF_FFFF, w2 & 0xFFFF_FFFF, w3 & 0xFFFF_FFFF)


def decode_scope_packet(words, fs, *, span=1024):
    """Decode `sscope_scope_pl` 32-bit DMA packet into measurements, traces & 512x128 DPO."""
    w = np.asarray(words, dtype=np.uint32)
    if w.size < SCOPE_TRACE_WORDS:
        raise ValueError(f"short scope packet: {w.size} < {SCOPE_TRACE_WORDS}")
    magic = int(w[0])
    if magic != SCOPE_MAGIC:
        raise ValueError(f"bad scope packet magic 0x{magic:08x} (expected 0x{SCOPE_MAGIC:08x})")

    trig_code = int(w[1]) & 0xF
    trig_status = TRIG_STATUS_NAMES.get(trig_code, "FREE")
    start_sample = int(w[2])
    sweeps = int(w[3])
    vmin_code = _i16(int(w[4]) & 0xFFFF)
    vmax_code = _i16((int(w[4]) >> 16) & 0xFFFF)
    s_sum = _i64_from_u32_pair(w[5], w[6])
    s_sum_sq = _u64_from_u32_pair(w[7], w[8])
    rises = int(w[9])
    rise_span = int(np.int32(w[10]))
    high_cnt = int(w[11])

    sp = max(64, int(span))
    scale = 1.0 / 32768.0
    vmin = vmin_code * scale
    vmax = vmax_code * scale
    vpp = vmax - vmin
    vmean = (s_sum / float(sp)) * scale
    vrms = float(np.sqrt(max(0.0, s_sum_sq / float(sp)))) * scale
    duty_pct = 100.0 * (high_cnt / float(sp))
    if rises >= 2 and rise_span > 0:
        period_samples = rise_span / float(rises - 1)
        period_s = period_samples / float(fs)
        freq_hz = float(fs) / period_samples
    else:
        period_s = None
        freq_hz = None

    p0 = w[12 : 12 + SCOPE_COLS]
    p1 = w[12 + SCOPE_COLS : 12 + 2 * SCOPE_COLS]
    live = (p0 & 0xFFFF).astype(np.uint16).view(np.int16).astype(np.float32) * np.float32(scale)
    mx   = (p0 >> 16).astype(np.uint16).view(np.int16).astype(np.float32) * np.float32(scale)
    mn   = (p1 & 0xFFFF).astype(np.uint16).view(np.int16).astype(np.float32) * np.float32(scale)

    dpo = None
    if w.size >= SCOPE_FULL_WORDS:
        dpo = w[SCOPE_TRACE_WORDS : SCOPE_FULL_WORDS].view(np.uint8).reshape(SCOPE_COLS, SCOPE_DPO_H).copy()

    return {
        "magic": magic,
        "trig_status": trig_status,
        "start_sample": start_sample,
        "sweeps": sweeps,
        "live": live,
        "min": mn,
        "max": mx,
        "dpo": dpo,
        "measurements": {
            "vmin": vmin,
            "vmax": vmax,
            "vpp": vpp,
            "vmean": vmean,
            "vrms": vrms,
            "freq_hz": freq_hz,
            "period_s": period_s,
            "duty_pct": duty_pct,
            "rise_s": None,
            "snr_db": None,
            "enob": None,
        },
    }


def encode_vna_cfg(
    freq_hz,
    *,
    n_samples=4096,
    warmup=64,
    port=0,
    amplitude=0.0,
    tx_enable=False,
    vna_fs=VNA_FS_HZ,
):
    """Pack 2x 64-bit config beats for `sscope_vna_pl`."""
    unlock = VNA_TX_UNLOCK_MAGIC if tx_enable else 0
    amp_q15 = max(0, min(32767, int(round(float(amplitude) * 32767.0)))) if tx_enable else 0
    w1 = ((1 if tx_enable else 0) & 1) | ((int(port) & 1) << 1) | (amp_q15 << 16)
    phase_step = int(round((float(freq_hz) / float(vna_fs)) * (1 << 32))) & 0xFFFF_FFFF
    w3 = (int(n_samples) & 0x00FF_FFFF) | ((int(warmup) & 0xFF) << 24)
    beat0 = (unlock & 0xFFFF_FFFF) | ((w1 & 0xFFFF_FFFF) << 32)
    beat1 = (phase_step & 0xFFFF_FFFF) | ((w3 & 0xFFFF_FFFF) << 32)
    return beat0, beat1


def decode_vna_packet(words, *, n_samples=4096):
    """Decode `sscope_vna_pl` 17-word coherent IQ packet into `(a1, b1, a2, b2, clip_mask)`."""
    w = np.asarray(words, dtype=np.uint32)
    if w.size < VNA_IQ_WORDS:
        raise ValueError(f"short vna packet: {w.size} < {VNA_IQ_WORDS}")
    # Scale: LO peaks at 16384 (2^14), ADC full scale is 32768 (2^15), coherent sum over N -> / (N * 2^28)
    norm = 2.0 / (float(max(1, int(n_samples))) * 16384.0 * 32768.0)
    ch = []
    for idx in range(4):
        re = _i64_from_u32_pair(w[4 * idx], w[4 * idx + 1])
        im = _i64_from_u32_pair(w[4 * idx + 2], w[4 * idx + 3])
        ch.append(complex(re * norm, im * norm))
    clip_mask = int(w[16]) & 0xF
    return ch[0], ch[1], ch[2], ch[3], clip_mask


class _OverlayTransport:
    """Thin PYNQ Overlay / MMIO / AXI-DMA transport for `sscope_rfsoc4x2.bit`."""

    ACTIVE_TILES = (0, 2)
    TILE_MASK = 0x5  # Tiles 0 & 2 on RFSoC 4x2

    def __init__(self, bitstream: Path):
        self.bitstream = Path(bitstream).resolve(strict=True)
        self.overlay = None
        self.mts_info = {}
        self._bufs = []

    @staticmethod
    def _wait_clk_wiz_lock(clk_wiz, timeout_s=2.0):
        deadline = time.monotonic() + timeout_s
        while not (int(clk_wiz.read(0x04)) & 1):
            if time.monotonic() > deadline:
                raise TimeoutError(f"mts_clk_wiz failed to lock (status=0x{int(clk_wiz.read(0x04)):08x})")
            time.sleep(0.005)

    @staticmethod
    def _ensure_tiles_started(rfdc, tiles, timeout_s=2.0):
        for kind, arr in (("DAC", rfdc.dac_tiles), ("ADC", rfdc.adc_tiles)):
            for idx in tiles:
                tile = arr[idx]
                if tile.IPStatus.get("State", 0) != 15:
                    tile.StartUp()
            deadline = time.monotonic() + timeout_s
            for idx in tiles:
                tile = arr[idx]
                while tile.IPStatus.get("State", 0) != 15:
                    if time.monotonic() > deadline:
                        raise TimeoutError(f"RFDC {kind} tile {idx} failed to reach state 15 ({tile.IPStatus})")
                    time.sleep(0.01)

    @staticmethod
    def _setup_fifo(tile, enable):
        if hasattr(tile, "SetupFIFO"):
            tile.SetupFIFO(bool(enable))
        elif hasattr(tile, "SetupFIFOBoth"):
            tile.SetupFIFOBoth(bool(enable))

    def _run_mts(self, rfdc, clk_wiz):
        import xrfdc

        # 1. Confirm tiles reached IPSM state 15
        self._ensure_tiles_started(rfdc, self.ACTIVE_TILES)

        # 2. Initialize MTS on lowest active tile, then reset MMCM + tile FIFOs (AMD UG269 / rfdc_control)
        if hasattr(rfdc, "mts_dac_config") and hasattr(rfdc, "mts_dac"):
            rfdc.mts_dac_config.Tiles = 1 << self.ACTIVE_TILES[0]
            rfdc.mts_dac_config.SysRef_Enable = 1
            rfdc.mts_dac_config.Target_Latency = -1
            rfdc.mts_dac()
        if hasattr(rfdc, "mts_adc_config") and hasattr(rfdc, "mts_adc"):
            rfdc.mts_adc_config.Tiles = 1 << self.ACTIVE_TILES[0]
            rfdc.mts_adc_config.SysRef_Enable = 1
            rfdc.mts_adc_config.Target_Latency = -1
            rfdc.mts_adc()

        clk_wiz.write(0x00, 0x0A)
        self._wait_clk_wiz_lock(clk_wiz)

        for idx in self.ACTIVE_TILES:
            rfdc.dac_tiles[idx].Reset()
        for idx in self.ACTIVE_TILES:
            self._setup_fifo(rfdc.adc_tiles[idx], False)
        for idx in self.ACTIVE_TILES:
            self._setup_fifo(rfdc.adc_tiles[idx], True)
            self._setup_fifo(rfdc.dac_tiles[idx], True)
        self._ensure_tiles_started(rfdc, self.ACTIVE_TILES)

        # 3. Synchronize both active DAC tiles (0x5) and both active ADC tiles (0x5)
        if hasattr(rfdc, "mts_dac_config") and hasattr(rfdc, "mts_dac"):
            rfdc.mts_dac_config.Tiles = self.TILE_MASK
            rfdc.mts_dac_config.SysRef_Enable = 1
            rfdc.mts_dac_config.Target_Latency = -1
            rfdc.mts_dac()
        if hasattr(rfdc, "mts_adc_config") and hasattr(rfdc, "mts_adc"):
            rfdc.mts_adc_config.Tiles = self.TILE_MASK
            rfdc.mts_adc_config.SysRef_Enable = 1
            rfdc.mts_adc_config.Target_Latency = -1
            rfdc.mts_adc()

        # 4. Gate analog SYSREF reception after alignment completes
        if hasattr(xrfdc, "_lib") and hasattr(xrfdc, "_ffi"):
            if not hasattr(xrfdc._lib, "XRFdc_MTS_Sysref_Config"):
                xrfdc._ffi.cdef(
                    "u32 XRFdc_MTS_Sysref_Config(XRFdc *InstancePtr, "
                    "XRFdc_MultiConverter_Sync_Config *DACSyncConfigPtr, "
                    "XRFdc_MultiConverter_Sync_Config *ADCSyncConfigPtr, u32 SysRefEnable);"
                )
            st = xrfdc._lib.XRFdc_MTS_Sysref_Config(
                rfdc._instance, rfdc.mts_dac_config, rfdc.mts_adc_config, 0
            )
            if st:
                raise RuntimeError(f"RFDC SYSREF gating failed (status=0x{int(st):x})")

        for idx in self.ACTIVE_TILES:
            self._setup_fifo(rfdc.adc_tiles[idx], True)
            self._setup_fifo(rfdc.dac_tiles[idx], True)

        self.mts_info = {
            "adc_tiles": self.TILE_MASK,
            "dac_tiles": self.TILE_MASK,
            "adc_latency": [int(rfdc.mts_adc_config.Latency[i]) for i in self.ACTIVE_TILES],
            "dac_latency": [int(rfdc.mts_dac_config.Latency[i]) for i in self.ACTIVE_TILES],
            "adc_offset": [int(rfdc.mts_adc_config.Offset[i]) for i in self.ACTIVE_TILES],
            "dac_offset": [int(rfdc.mts_dac_config.Offset[i]) for i in self.ACTIVE_TILES],
        }
        print(
            f"RFSoC 4x2 PL MTS synced: ADC tiles=0x5 lat={self.mts_info['adc_latency']} "
            f"off={self.mts_info['adc_offset']} | DAC tiles=0x5 lat={self.mts_info['dac_latency']}",
            flush=True,
        )

    def open(self):
        # Ensure patched PYNQ 3.0.1 MTS binding (ORU_RFDC_BINDING) or native PYNQ 4.0.0 xrfdc
        # is imported BEFORE pynq.Overlay loads xrfdc.
        from rfsoc import require_sync
        require_sync()

        from pynq import Overlay, allocate
        import xrfclk

        # Program RFSoC 4x2 LMK04828 (245.76 MHz -> 122.88 MHz PL OUT8) & LMX2594 (491.52 MHz)
        xrfclk.set_ref_clks(lmk_freq=245.76, lmx_freq=491.52)
        time.sleep(0.05)

        self.overlay = Overlay(str(self.bitstream))
        clk_wiz = self.overlay.mts_clk_wiz
        self._wait_clk_wiz_lock(clk_wiz)
        self._run_mts(self.overlay.rfdc, clk_wiz)

        # Allocate reusable CMA DMA buffers once (zero per-frame allocation!)
        self.spec_rx_buf  = allocate(shape=(SPEC_FULL_WORDS,), dtype=np.uint32)
        self.scope_rx_buf = allocate(shape=(SCOPE_FULL_WORDS,), dtype=np.uint32)
        self.vna_tx_buf   = allocate(shape=(2,), dtype=np.uint64)
        self.vna_rx_buf   = allocate(shape=(VNA_IQ_WORDS,), dtype=np.uint32)
        self.raw_rx_buf   = allocate(shape=(SPEC_FFT_N,), dtype=np.uint64)
        self._bufs = [self.spec_rx_buf, self.scope_rx_buf, self.vna_tx_buf, self.vna_rx_buf, self.raw_rx_buf]
        self.has_disp_dma = hasattr(self.overlay, "disp_dma")
        if self.has_disp_dma:
            self.disp_tx_buf = allocate(shape=(DISP_CMD_MAX_WORDS,), dtype=np.uint32)
            self.disp_done_buf = allocate(shape=(1,), dtype=np.uint32)
            self._bufs.extend([self.disp_tx_buf, self.disp_done_buf])
        self._active_rx = {}

    def close(self):
        for buf in self._bufs:
            try:
                buf.freebuffer()
            except Exception:
                pass
        self._bufs = []
        self._active_rx = {}
        self.overlay = None

    def write_gpio(self, name, ch1, ch2=None):
        mmio = getattr(self.overlay, name)
        mmio.write(GPIO_CH1_DATA, int(ch1) & 0xFFFF_FFFF)
        if ch2 is not None:
            mmio.write(GPIO_CH2_DATA, int(ch2) & 0xFFFF_FFFF)

    def read_gpio_ch2(self, name):
        return int(getattr(self.overlay, name).read(GPIO_CH2_DATA))

    def dma_recv(self, dma_name, buf, nwords, timeout_s=1.0):
        dma = getattr(self.overlay, dma_name)
        nbytes = int(nwords) * int(buf.dtype.itemsize)
        dma.recvchannel.transfer(buf, start=0, nbytes=nbytes)
        self._active_rx[dma_name] = (buf, int(nwords))
        return buf[:nwords]

    def dma_wait_recv(self, dma_name, timeout_s=1.0):
        dma = getattr(self.overlay, dma_name)
        ch = dma.recvchannel
        deadline = time.monotonic() + timeout_s
        while not ch.idle:
            if ch.error:
                raise RuntimeError(f"{dma_name} S2MM DMA error (sr=0x{int(ch._mmio.read(ch._offset + 4)):08x})")
            if time.monotonic() > deadline:
                raise TimeoutError(f"{dma_name} S2MM timeout (sr=0x{int(ch._mmio.read(ch._offset + 4)):08x})")
            time.sleep(0.0002)
        buf, _ = self._active_rx.pop(dma_name, (None, 0))
        if buf is not None and hasattr(buf, "invalidate"):
            buf.invalidate()

    def dma_send(self, dma_name, buf, nwords, timeout_s=1.0):
        dma = getattr(self.overlay, dma_name)
        ch = dma.sendchannel
        if hasattr(buf, "flush"):
            buf.flush()
        nbytes = int(nwords) * int(buf.dtype.itemsize)
        ch.transfer(buf, start=0, nbytes=nbytes)
        deadline = time.monotonic() + timeout_s
        while not ch.idle:
            if ch.error:
                raise RuntimeError(f"{dma_name} MM2S DMA error (sr=0x{int(ch._mmio.read(ch._offset + 4)):08x})")
            if time.monotonic() > deadline:
                raise TimeoutError(f"{dma_name} MM2S timeout (sr=0x{int(ch._mmio.read(ch._offset + 4)):08x})")
            time.sleep(0.0002)


class PlCapture:
    """Hardware-accelerated RFSoC 4x2 capture & PL instrument driver (`sscope_rfsoc4x2.bit`).

    Drop-in compatible with `rfsoc.Capture` (`fs`, `size`, `period`, `read()`), while also
    exposing `read_spec()`, `read_scope()`, and TX-safety-gated `vna_sweep()` directly from
    the three Siderix-compiled PL engines.
    """

    fs = 4_915_200_000
    vna_fs = VNA_FS_HZ
    period = 8192
    capacity = SPEC_FFT_N
    has_pl_engines = True

    def __init__(self, bitstream=None, *, size=SPEC_FFT_N, allow_tx=False, transport=None):
        if not isinstance(size, Integral) or int(size) != SPEC_FFT_N:
            raise ValueError(f"PlCapture burst size is fixed to {SPEC_FFT_N} samples")
        if type(allow_tx) is not bool:
            raise TypeError("allow_tx must be a boolean")
        if bitstream is None and transport is None:
            raise ValueError("bitstream path or transport must be provided")
        self.size = int(size)
        self.bitstream = Path(bitstream).resolve() if bitstream is not None else None
        self._allow_tx = allow_tx
        self._tr = transport
        self._owns_tr = transport is None
        self._ctrl = 0
        self._open = False

    def __enter__(self):
        if self._open:
            raise RuntimeError("PlCapture is already open")
        if self._owns_tr:
            require_sync()
            self._tr = _OverlayTransport(self.bitstream)
        self._tr.open()
        self._open = True
        try:
            self._ctrl = 0
            self._write_ctrl()  # Hardware safety: tx_arm=0, free_run=0
        except BaseException:
            self._close()
            raise
        return self

    def _close(self):
        if self._open:
            try:
                self._mute_tx()
            finally:
                self._open = False
                self._tr.close()

    def __exit__(self, *exc):
        self._close()

    def _write_ctrl(self):
        # Enforce strict hardware TX mute unless allow_tx was explicitly enabled
        if not self._allow_tx:
            self._ctrl &= ~CTRL_TX_ARM
        self._tr.write_gpio("ctrl_gpio", self._ctrl)

    def _mute_tx(self):
        self._ctrl &= ~(CTRL_TX_ARM | CTRL_SPEC_FREE_RUN | CTRL_SCOPE_FREE_RUN)
        self._write_ctrl()

    @property
    def has_pl_display(self):
        """True when the loaded overlay includes `sscope_display_pl` + `disp_dma`."""
        return bool(self._tr is not None and getattr(self._tr, "has_disp_dma", False))

    def render_display(self, cmd_words, *, timeout_s=1.0):
        """Stream compact scene commands to `sscope_display_pl` and wait for DDR4 commit."""
        if not self._open:
            raise RuntimeError("PlCapture is not open")
        if not self.has_pl_display:
            raise RuntimeError("loaded overlay does not include sscope_display_pl (disp_dma)")
        words = np.ascontiguousarray(cmd_words, dtype=np.uint32).reshape(-1)
        n = int(words.size)
        if n == 0 or n > DISP_CMD_MAX_WORDS:
            raise ValueError(f"display command packet length {n} out of range 1..{DISP_CMD_MAX_WORDS}")
        self._tr.disp_tx_buf[:n] = words
        view = self._tr.dma_recv("disp_dma", self._tr.disp_done_buf, 1, timeout_s=timeout_s)
        self._tr.dma_send("disp_dma", self._tr.disp_tx_buf, n, timeout_s=timeout_s)
        self._tr.dma_wait_recv("disp_dma", timeout_s=timeout_s)
        done = int(view[0])
        if (done >> 16) != DISP_DONE_MAGIC_HI:
            raise RuntimeError(f"bad display done magic 0x{done:08x}")
        if not ((done >> 15) & 1):
            raise RuntimeError(f"sscope_display_pl S2MM error (done=0x{done:08x})")
        return done

    def status(self):
        """Read hardware status register from `pl_router`."""
        s = self._tr.read_gpio_ch2("ctrl_gpio")
        return {
            "mts_locked": bool(s & 1),
            "burst_busy": bool(s & 2),
            "tx_armed": bool(s & 4),
            "vna_busy": bool(s & 8),
            "rx_nonempty": (s >> 4) & 0xF,
            "raw_done_cnt": (s >> 8) & 0xFF,
            "spec_burst_cnt": (s >> 16) & 0xFF,
            "scope_burst_cnt": (s >> 24) & 0xFF,
        }

    def read(self):
        """Capture simultaneous 4-channel int16 burst (shape `(4, 16384)`, ADC A..D)."""
        if not self._open:
            raise RuntimeError("PlCapture is not open")
        view = self._tr.dma_recv("raw_dma", self._tr.raw_rx_buf, self.size)
        self._ctrl ^= CTRL_RAW_REQ_TOG
        self._write_ctrl()
        self._tr.dma_wait_recv("raw_dma")
        # Each u64 packs {ADC_D(16), ADC_C(16), ADC_B(16), ADC_A(16)}
        raw_i16 = np.asarray(view, dtype=np.uint64).view(np.int16).reshape(self.size, 4)
        return np.ascontiguousarray(raw_i16.T)

    def read_spec(
        self,
        controls,
        *,
        channel=None,
        passband=None,
        reset_ch=False,
        freeze_latch=False,
        emit_dpx=False,
        dpx_clear=False,
        dpx_decay=False,
        dpx_decay_sh=3,
        free_run=True,
    ):
        """Run/read `sscope_spec_pl` for one channel (1536 cols Live/Max/Min/Avg/Hold + DPX)."""
        if not self._open:
            raise RuntimeError("PlCapture is not open")
        ch = controls.channel if channel is None else int(channel)
        (lo_hz, hi_hz), nz, _ = effective_band(self.fs, controls, passband)
        nyq = 0.5 * self.fs
        df = self.fs / float(SPEC_FFT_N)
        if nz % 2 == 1:
            b0 = int(round((lo_hz - (nz - 1) * nyq) / df))
            b1 = int(round((hi_hz - (nz - 1) * nyq) / df))
        else:
            b0 = int(round((nz * nyq - hi_hz) / df))
            b1 = int(round((nz * nyq - lo_hz) / df))
        bin_start = max(0, min(SPEC_BINS - 1, min(b0, b1)))
        bin_stop = max(bin_start, min(SPEC_BINS - 1, max(b0, b1)))

        w0, w1, w2, w3 = encode_spec_cfg(
            channel=ch,
            window=controls.window,
            bin_start=bin_start,
            bin_stop=bin_stop,
            avg_count=controls.avg_count,
            ref_db=controls.ref_db,
            bottom_db=controls.spec_bottom_db,
            reset_ch=reset_ch,
            freeze_latch=freeze_latch,
            emit_trace=True,
            emit_dpx=emit_dpx,
            dpx_clear=dpx_clear,
            dpx_decay=dpx_decay,
            dpx_decay_sh=dpx_decay_sh,
        )
        self._tr.write_gpio("spec_cfg0_gpio", w0, w1)
        self._tr.write_gpio("spec_cfg1_gpio", w2, w3)

        nwords = SPEC_FULL_WORDS if emit_dpx else SPEC_TRACE_WORDS
        view = self._tr.dma_recv("spec_dma", self._tr.spec_rx_buf, nwords)
        if free_run:
            self._ctrl |= CTRL_SPEC_FREE_RUN
        else:
            self._ctrl &= ~CTRL_SPEC_FREE_RUN
        self._ctrl &= ~CTRL_SCOPE_FREE_RUN
        self._ctrl ^= CTRL_SPEC_EMIT_TOG
        self._write_ctrl()
        self._tr.dma_wait_recv("spec_dma")
        return decode_spec_packet(view, self.fs, nz=nz, passband=passband)

    def read_scope(
        self,
        controls,
        *,
        channel=None,
        force=False,
        reset_persist=False,
        emit_dpo=False,
        dpo_decay_sh=2,
        free_run=True,
    ):
        """Run/read `sscope_scope_pl` for one channel (HW trigger + 512 cols + DPO + meas)."""
        if not self._open:
            raise RuntimeError("PlCapture is not open")
        ch = (controls.channel if channel is None else int(channel)) & 3
        w0, w1, w2, w3 = encode_scope_cfg(
            edge=controls.edge,
            level=controls.level,
            holdoff=controls.holdoff,
            span=controls.span,
            h_pos=controls.h_pos,
            normal_mode=(controls.trig_mode == "normal"),
            force=force,
            reset_persist=reset_persist,
            emit_frame=True,
            emit_dpo=emit_dpo,
            dpo_decay_sh=dpo_decay_sh,
            gain=controls.ch_gains[ch],
            offset_div=controls.ch_offsets[ch],
        )
        self._tr.write_gpio("scope_cfg0_gpio", w0, w1)
        self._tr.write_gpio("scope_cfg1_gpio", w2, w3)

        nwords = SCOPE_FULL_WORDS if emit_dpo else SCOPE_TRACE_WORDS
        view = self._tr.dma_recv("scope_dma", self._tr.scope_rx_buf, nwords)
        self._ctrl = (self._ctrl & ~(3 << CTRL_SCOPE_CH_SHIFT)) | (ch << CTRL_SCOPE_CH_SHIFT)
        if free_run:
            self._ctrl |= CTRL_SCOPE_FREE_RUN
        else:
            self._ctrl &= ~CTRL_SCOPE_FREE_RUN
        self._ctrl &= ~CTRL_SPEC_FREE_RUN
        self._ctrl ^= CTRL_SCOPE_EMIT_TOG
        self._write_ctrl()
        self._tr.dma_wait_recv("scope_dma")
        sp_pow = int(np.clip(round(np.log2(max(64, min(8192, int(controls.span))))), 6, 13))
        return decode_scope_packet(view, self.fs, span=1 << sp_pow)

    def vna_sweep(self, start_hz, stop_hz, points, amplitude, *, averages=1, n_samples=4096, warmup=64):
        """Hardware 2T2R stepped-CW VNA sweep via `sscope_vna_pl`. Strictly requires `allow_tx=True`."""
        if not self._allow_tx:
            raise PermissionError("transmit requires explicit allow_tx=True")
        if not self._open:
            raise RuntimeError("PlCapture is not open")
        if not (0.0 < float(amplitude) <= 1.0):
            raise ValueError("amplitude must be in (0, 1]")
        if not (100e3 <= float(start_hz) < float(stop_hz) <= 0.49 * self.vna_fs):
            raise ValueError(f"PL VNA sweep frequency must be in 0.1..{0.49 * self.vna_fs / 1e6:.2f} MHz")
        if isinstance(points, bool) or not isinstance(points, (int, np.integer)) or int(points) < 2:
            raise ValueError("points must be an integer >= 2")
        if isinstance(averages, bool) or not isinstance(averages, (int, np.integer)) or int(averages) < 1:
            raise ValueError("averages must be a positive integer")

        freqs = np.linspace(float(start_hz), float(stop_hz), int(points), dtype=np.float64)
        s = np.zeros((len(freqs), 2, 2), dtype=np.complex128)

        # Pause background spec/scope free-run and arm hardware TX gate only for sweep duration
        self._ctrl = (self._ctrl & ~(CTRL_SPEC_FREE_RUN | CTRL_SCOPE_FREE_RUN)) | CTRL_TX_ARM
        self._write_ctrl()
        try:
            for port in (0, 1):
                for i, hz in enumerate(freqs):
                    b0, b1 = encode_vna_cfg(
                        hz, n_samples=n_samples, warmup=warmup,
                        port=port, amplitude=amplitude, tx_enable=True, vna_fs=self.vna_fs,
                    )
                    for _ in range(int(averages)):
                        view = self._tr.dma_recv("vna_dma", self._tr.vna_rx_buf, VNA_IQ_WORDS)
                        self._tr.vna_tx_buf[0] = b0
                        self._tr.vna_tx_buf[1] = b1
                        self._tr.dma_send("vna_dma", self._tr.vna_tx_buf, 2)
                        self._tr.dma_wait_recv("vna_dma")
                        a1, b1v, a2, b2v, clip_mask = decode_vna_packet(view, n_samples=n_samples)
                        if clip_mask:
                            raise ValueError(f"ADC clipping (mask=0x{clip_mask:x}) at {hz} Hz driving port {port + 1}")
                        ref = a1 if port == 0 else a2
                        if abs(ref) < 1e-4:
                            raise ValueError(f"weak reference a{port + 1} at {hz} Hz")
                        s[i, 0, port] += b1v / ref
                        s[i, 1, port] += b2v / ref
            return freqs, s / float(averages)
        finally:
            self._mute_tx()
