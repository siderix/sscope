# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
"""Offline unit tests for `pl_rfsoc.py` (`PlCapture`, packet codecs, TX safety & `Bench` PL offload)."""

from pathlib import Path
import struct
import json
import unittest

import numpy as np

import pl_display as pld
import pl_rfsoc as pl
from measure import Controls, Demo
from sscope import Bench, parse
import vna


def _make_spec_packet(
    *, ch=0, sweeps=42, bin_start=0, bin_stop=pl.SPEC_BINS - 1,
    live_db=-40.0, max_db=-20.0, min_db=-80.0, avg_db=-38.0, hold_db=-35.0,
    peak_bin=2048, peak_db=-10.0, with_dpx=True,
):
    n = pl.SPEC_FULL_WORDS if with_dpx else pl.SPEC_TRACE_WORDS
    w = np.zeros(n, dtype=np.uint32)
    w[0] = pl.SPEC_MAGIC
    w[1] = ch & 3
    w[2] = sweeps
    w[3] = (bin_start & 0xFFFF) | ((bin_stop & 0xFFFF) << 16)
    w[4] = peak_bin
    w[5] = np.uint32(np.int32(int(round(peak_db * 16.0))))
    for p in range(1, 4):
        w[4 + 2 * p] = 0
        w[5 + 2 * p] = np.uint32(np.int32(-2400))
    db_sum = int(round(live_db * 16.0)) * (bin_stop - bin_start + 1)
    w[12] = db_sum & 0xFFFF_FFFF
    w[13] = (db_sum >> 32) & 0xFFFF_FFFF
    w[14] = bin_stop - bin_start + 1
    w[15] = pl.SPEC_COLS | ((1 << 16) if with_dpx else 0)

    # Slight linear slope across columns so Nyquist zone flip is testable
    cols = np.arange(pl.SPEC_COLS, dtype=np.int32)
    lv_q4 = (int(round(live_db * 16.0)) + (cols // 64)).astype(np.int16).view(np.uint16).astype(np.uint32)
    mx_q4 = np.full(pl.SPEC_COLS, int(round(max_db * 16.0)), dtype=np.int16).view(np.uint16).astype(np.uint32)
    mn_q4 = np.full(pl.SPEC_COLS, int(round(min_db * 16.0)), dtype=np.int16).view(np.uint16).astype(np.uint32)
    av_q4 = np.full(pl.SPEC_COLS, int(round(avg_db * 16.0)), dtype=np.int16).view(np.uint16).astype(np.uint32)
    hd_q4 = np.full(pl.SPEC_COLS, int(round(hold_db * 16.0)), dtype=np.int16).view(np.uint16).astype(np.uint32)

    w[16 : 16 + pl.SPEC_COLS] = lv_q4 | (mx_q4 << 16)
    w[16 + pl.SPEC_COLS : 16 + 2 * pl.SPEC_COLS] = mn_q4 | (av_q4 << 16)
    w[16 + 2 * pl.SPEC_COLS : 16 + 3 * pl.SPEC_COLS] = hd_q4
    if with_dpx:
        dpx = np.zeros((pl.SPEC_DPX_W, pl.SPEC_DPX_H), dtype=np.uint8)
        dpx[10, 20] = 77
        w[pl.SPEC_TRACE_WORDS : pl.SPEC_FULL_WORDS] = dpx.reshape(-1).view(np.uint32)
    return w


def _make_scope_packet(*, trig_code=1, sweeps=17, span=1024, with_dpo=True):
    n = pl.SCOPE_FULL_WORDS if with_dpo else pl.SCOPE_TRACE_WORDS
    w = np.zeros(n, dtype=np.uint32)
    w[0] = pl.SCOPE_MAGIC
    w[1] = trig_code
    w[2] = 128
    w[3] = sweeps
    vmin, vmax = -16384, 16384
    w[4] = (vmin & 0xFFFF) | ((vmax & 0xFFFF) << 16)
    w[5] = 0
    w[6] = 0
    sum_sq = int(span) * (11585 ** 2)  # ~0.3535 Vrms
    w[7] = sum_sq & 0xFFFF_FFFF
    w[8] = (sum_sq >> 32) & 0xFFFF_FFFF
    w[9] = 5       # 5 rising edges
    w[10] = 400    # span of 4 periods = 100 samples/period -> 49.152 MHz @ 4.9152 GS/s
    w[11] = span // 2

    lv = (np.sin(np.linspace(0, 4 * np.pi, pl.SCOPE_COLS)) * 16384).astype(np.int16).view(np.uint16).astype(np.uint32)
    mx = np.full(pl.SCOPE_COLS, 16384, dtype=np.int16).view(np.uint16).astype(np.uint32)
    mn = np.full(pl.SCOPE_COLS, -16384, dtype=np.int16).view(np.uint16).astype(np.uint32)
    w[12 : 12 + pl.SCOPE_COLS] = lv | (mx << 16)
    w[12 + pl.SCOPE_COLS : 12 + 2 * pl.SCOPE_COLS] = mn
    if with_dpo:
        dpo = np.zeros((pl.SCOPE_COLS, pl.SCOPE_DPO_H), dtype=np.uint8)
        dpo[256, 64] = 99
        w[pl.SCOPE_TRACE_WORDS : pl.SCOPE_FULL_WORDS] = dpo.reshape(-1).view(np.uint32)
    return w


def _make_vna_packet(waves, *, n_samples=4096, clip_mask=0):
    w = np.zeros(pl.VNA_IQ_WORDS, dtype=np.uint32)
    scale = (float(n_samples) * 16384.0 * 32768.0) / 2.0
    for idx, z in enumerate(waves):
        re = int(round(z.real * scale))
        im = int(round(z.imag * scale))
        w[4 * idx + 0] = re & 0xFFFF_FFFF
        w[4 * idx + 1] = (re >> 32) & 0xFFFF_FFFF
        w[4 * idx + 2] = im & 0xFFFF_FFFF
        w[4 * idx + 3] = (im >> 32) & 0xFFFF_FFFF
    w[16] = clip_mask & 0xF
    return w


class _MockTransport:
    """In-memory mock of `_OverlayTransport` enforcing hardware TX interlock checks."""

    def __init__(self, *, dut_s=None, inject_clip=False):
        self.dut_s = dut_s if dut_s is not None else np.array([[0.2 - 0.1j, 0.05 + 0.02j], [0.8 + 0.3j, -0.15 + 0.25j]])
        self.inject_clip = inject_clip
        self.gpios = {}
        self.ctrl_history = []
        self.vna_cfgs = []
        self.opened = False
        self.closed = False
        self.spec_sweeps = 0
        self.scope_sweeps = 0

    def open(self):
        self.opened = True
        self.has_disp_dma = True
        self.spec_rx_buf = np.zeros(pl.SPEC_FULL_WORDS, dtype=np.uint32)
        self.scope_rx_buf = np.zeros(pl.SCOPE_FULL_WORDS, dtype=np.uint32)
        self.vna_tx_buf = np.zeros(2, dtype=np.uint64)
        self.vna_rx_buf = np.zeros(pl.VNA_IQ_WORDS, dtype=np.uint32)
        self.raw_rx_buf = np.zeros(pl.SPEC_FFT_N, dtype=np.uint64)
        self.disp_tx_buf = np.zeros(pl.DISP_CMD_MAX_WORDS, dtype=np.uint32)
        self.disp_done_buf = np.zeros(1, dtype=np.uint32)
        self.disp_packets = []

    def close(self):
        self.closed = True

    def write_gpio(self, name, ch1, ch2=None):
        self.gpios[name] = (int(ch1), int(ch2) if ch2 is not None else 0)
        if name == "ctrl_gpio":
            self.ctrl_history.append(int(ch1))

    def read_gpio_ch2(self, name):
        tx_armed = 1 if (self.gpios.get("ctrl_gpio", (0, 0))[0] & pl.CTRL_TX_ARM) else 0
        return 1 | (tx_armed << 2) | ((self.spec_sweeps & 0xFF) << 16) | ((self.scope_sweeps & 0xFF) << 24)

    def dma_recv(self, dma_name, buf, nwords, timeout_s=1.0):
        self._pending_dma = (dma_name, buf, nwords)
        return buf[:nwords]

    def dma_send(self, dma_name, buf, nwords, timeout_s=1.0):
        if dma_name == "vna_dma":
            b0, b1 = int(buf[0]), int(buf[1])
            self.vna_cfgs.append((b0, b1))
            unlock = b0 & 0xFFFF_FFFF
            w1 = (b0 >> 32) & 0xFFFF_FFFF
            w3 = (b1 >> 32) & 0xFFFF_FFFF
            tx_en = bool(w1 & 1)
            port = (w1 >> 1) & 1
            amp = ((w1 >> 16) & 0x7FFF) / 32767.0
            n_samp = w3 & 0x00FF_FFFF
            ctrl_armed = bool(self.gpios.get("ctrl_gpio", (0, 0))[0] & pl.CTRL_TX_ARM)
            # Enforce BOTH hardware interlocks in the mock!
            if tx_en and unlock == pl.VNA_TX_UNLOCK_MAGIC and ctrl_armed:
                if port == 0:
                    waves = [amp * 0.5, amp * 0.5 * self.dut_s[0, 0], 0.0, amp * 0.5 * self.dut_s[1, 0]]
                else:
                    waves = [0.0, amp * 0.5 * self.dut_s[0, 1], amp * 0.5, amp * 0.5 * self.dut_s[1, 1]]
            else:
                waves = [0.0, 0.0, 0.0, 0.0]
            pkt = _make_vna_packet(waves, n_samples=n_samp, clip_mask=(1 if self.inject_clip else 0))
            self.vna_rx_buf[: pl.VNA_IQ_WORDS] = pkt
        elif dma_name == "disp_dma":
            pkt = np.array(buf[:nwords], dtype=np.uint32, copy=True)
            self.disp_packets.append(pkt)
            seq = (int(pkt[0]) >> 8) & 0xFF
            fb_addr = int(pkt[1]) | (int(pkt[2]) << 32)
            ok = 1 if (fb_addr >= 0x0100_0000 and (fb_addr & 0xFFF) == 0) else 0
            err = 0 if ok else 1
            self.disp_done_buf[0] = (pl.DISP_DONE_MAGIC_HI << 16) | (ok << 15) | (err << 8) | seq

    def dma_wait_recv(self, dma_name, timeout_s=1.0):
        _, buf, nwords = self._pending_dma
        if dma_name == "spec_dma":
            self.spec_sweeps += 10
            w0, w1 = self.gpios["spec_cfg0_gpio"]
            ch = (w0 >> 3) & 3
            bs = w1 & 0xFFFF
            be = (w1 >> 16) & 0xFFFF
            with_dpx = bool(w0 & pl.SPEC_FLAG_EMIT_DPX)
            pkt = _make_spec_packet(ch=ch, sweeps=self.spec_sweeps, bin_start=bs, bin_stop=be, with_dpx=with_dpx)
            buf[:nwords] = pkt[:nwords]
        elif dma_name == "scope_dma":
            self.scope_sweeps += 25
            w0, _ = self.gpios["scope_cfg0_gpio"]
            w2, _ = self.gpios["scope_cfg1_gpio"]
            with_dpo = bool(w0 & (1 << 5))
            span = w2 & 0xFFFF
            pkt = _make_scope_packet(trig_code=1, sweeps=self.scope_sweeps, span=span, with_dpo=with_dpo)
            buf[:nwords] = pkt[:nwords]
        elif dma_name == "disp_dma":
            buf[:nwords] = self.disp_done_buf[:nwords]
        elif dma_name == "raw_dma":
            idx = np.arange(pl.SPEC_FFT_N, dtype=np.int16)
            packed = np.empty((pl.SPEC_FFT_N, 4), dtype=np.int16)
            packed[:, 0] = idx
            packed[:, 1] = idx + 100
            packed[:, 2] = -idx
            packed[:, 3] = 2000
            buf[:nwords] = packed.view(np.uint64).reshape(-1)[:nwords]


class TestPlRfsocCodecs(unittest.TestCase):
    def test_spec_codec_nz1_and_nz2(self):
        w0, w1, w2, w3 = pl.encode_spec_cfg(
            channel=2, window="blackman_harris", bin_start=100, bin_stop=4096,
            avg_count=8, ref_db=-10.0, bottom_db=-110.0, reset_ch=True, emit_dpx=True,
        )
        self.assertEqual(w0 & 7, 1)
        self.assertEqual((w0 >> 3) & 3, 2)
        self.assertEqual((w0 >> 5) & 7, 3)
        self.assertTrue(bool(w0 & pl.SPEC_FLAG_RESET_CH))
        self.assertTrue(bool(w0 & pl.SPEC_FLAG_EMIT_DPX))

        pkt1 = pl.decode_spec_packet(_make_spec_packet(ch=2, with_dpx=True), pl.PlCapture.fs, nz=1)
        self.assertEqual(pkt1["ch"], 2)
        self.assertEqual(pkt1["live_db"].shape, (pl.SPEC_COLS,))
        self.assertAlmostEqual(float(pkt1["max_db"][0]), -20.0, places=3)
        self.assertAlmostEqual(float(pkt1["min_db"][0]), -80.0, places=3)
        self.assertAlmostEqual(float(pkt1["avg_db"][0]), -38.0, places=3)
        self.assertAlmostEqual(float(pkt1["hold_db"][0]), -35.0, places=3)
        self.assertEqual(pkt1["dpx"].shape, (pl.SPEC_DPX_W, pl.SPEC_DPX_H))
        self.assertEqual(int(pkt1["dpx"][10, 20]), 77)
        self.assertTrue(np.all(np.diff(pkt1["freq_hz"]) > 0))

        # Nyquist zone 2 must mirror frequencies cleanly so frequency still increases left->right
        pkt2 = pl.decode_spec_packet(_make_spec_packet(ch=2, with_dpx=True), pl.PlCapture.fs, nz=2)
        self.assertTrue(np.all(np.diff(pkt2["freq_hz"]) > 0))
        self.assertAlmostEqual(float(pkt2["live_db"][0]), float(pkt1["live_db"][-1]), places=3)
        self.assertEqual(int(pkt2["dpx"][pl.SPEC_DPX_W - 1 - 10, 20]), 77)

    def test_scope_codec(self):
        w0, w1, w2, w3 = pl.encode_scope_cfg(
            edge="falling", level=0.25, holdoff=64, span=1024, h_pos=-0.25,
            normal_mode=True, emit_dpo=True, gain=4, offset_div=1.0,
        )
        self.assertEqual(w0 & 3, 1)
        self.assertTrue(bool(w0 & (1 << 12)))
        self.assertEqual((w0 >> 9) & 7, 2)
        self.assertEqual(w2 & 0xFFFF, 1024)
        self.assertEqual((w2 >> 16) & 0xFFFF, 256)

        dec = pl.decode_scope_packet(_make_scope_packet(span=1024, with_dpo=True), pl.PlCapture.fs, span=1024)
        self.assertEqual(dec["trig_status"], "TRIG")
        self.assertAlmostEqual(dec["measurements"]["vpp"], 1.0, places=3)
        self.assertAlmostEqual(dec["measurements"]["duty_pct"], 50.0, places=2)
        self.assertAlmostEqual(dec["measurements"]["freq_hz"], 49.152e6, delta=1e3)
        self.assertEqual(dec["dpo"].shape, (pl.SCOPE_COLS, pl.SCOPE_DPO_H))
        self.assertEqual(int(dec["dpo"][256, 64]), 99)

    def test_vna_codec_and_unlock_magic(self):
        b0_off, _ = pl.encode_vna_cfg(10e6, tx_enable=False, amplitude=0.5)
        self.assertEqual(b0_off & 0xFFFF_FFFF, 0)  # NO unlock magic when tx_enable=False
        self.assertEqual((b0_off >> 32) & 1, 0)

        b0_on, _ = pl.encode_vna_cfg(10e6, tx_enable=True, port=1, amplitude=0.5)
        self.assertEqual(b0_on & 0xFFFF_FFFF, pl.VNA_TX_UNLOCK_MAGIC)
        self.assertEqual((b0_on >> 32) & 3, 3)

        waves = [0.5 + 0.0j, 0.1 - 0.05j, -0.25 + 0.1j, 0.4 + 0.2j]
        a1, b1, a2, b2, clip = pl.decode_vna_packet(_make_vna_packet(waves, n_samples=4096), n_samples=4096)
        self.assertEqual(clip, 0)
        for got, exp in zip((a1, b1, a2, b2), waves):
            self.assertAlmostEqual(got.real, exp.real, places=4)
            self.assertAlmostEqual(got.imag, exp.imag, places=4)


class TestPlCaptureSafetyAndBench(unittest.TestCase):
    def test_rx_only_refuses_tx_and_never_arms_dac(self):
        tr = _MockTransport()
        with pl.PlCapture(allow_tx=False, transport=tr) as cap:
            with self.assertRaises(PermissionError):
                cap.vna_sweep(10e6, 50e6, 5, 0.2)
            # Raw burst & spec & scope all work cleanly with tx_arm permanently 0
            raw = cap.read()
            self.assertEqual(raw.shape, (4, pl.SPEC_FFT_N))
            self.assertEqual(int(raw[0, 123]), 123)
            self.assertEqual(int(raw[1, 123]), 223)
            self.assertEqual(int(raw[2, 123]), -123)
            self.assertEqual(int(raw[3, 123]), 2000)
            self.assertFalse(any(c & pl.CTRL_TX_ARM for c in tr.ctrl_history))
            self.assertFalse(cap.status()["tx_armed"])

    def test_vna_sweep_recovers_s_matrix_and_always_remutes(self):
        dut = np.array([[0.2 - 0.1j, 0.05 + 0.02j], [0.8 + 0.3j, -0.15 + 0.25j]])
        tr = _MockTransport(dut_s=dut)
        with pl.PlCapture(allow_tx=True, transport=tr) as cap:
            f, s = cap.vna_sweep(10e6, 80e6, 5, 0.4, averages=2, n_samples=2048)
            self.assertEqual(f.shape, (5,))
            self.assertEqual(s.shape, (5, 2, 2))
            for i in range(5):
                np.testing.assert_allclose(s[i], dut, atol=1e-3)
            # Must re-mute hardware TX gate immediately after sweep!
            self.assertEqual(tr.ctrl_history[-1] & pl.CTRL_TX_ARM, 0)
            self.assertFalse(cap.status()["tx_armed"])

        # Even if a sweep aborts mid-way due to clipping, finally: MUST re-mute TX!
        tr_clip = _MockTransport(inject_clip=True)
        with pl.PlCapture(allow_tx=True, transport=tr_clip) as cap:
            with self.assertRaises(ValueError):
                cap.vna_sweep(10e6, 80e6, 5, 0.4)
            self.assertEqual(tr_clip.ctrl_history[-1] & pl.CTRL_TX_ARM, 0)

    def test_bench_pl_spectrum_and_scope_offload(self):
        tr = _MockTransport()
        with pl.PlCapture(allow_tx=False, transport=tr) as cap:
            bench = Bench(cap, None, Controls(view="spectrum", ch_max_hold=(True, False, False, False)), render_dp=True)
            frame = bench.tick()
            self.assertIsNotNone(frame)
            self.assertEqual(frame.shape, (1080, 1920))
            self.assertEqual(bench.source, "RFSOC 4X2 PL")
            self.assertIsNotNone(bench.snapshot["pl_dpx"])
            self.assertGreater(bench.snapshot["pl_sweeps"], 0)

            blob, _ = bench.pack_trace()
            jlen = struct.unpack_from("<I", blob, 0)[0]
            meta = json.loads(blob[4 : 4 + jlen].decode("utf-8"))
            self.assertIn("spec0", meta["arrays"])
            self.assertIn("spec0_max", meta["arrays"])
            self.assertIn("pl_dpx", meta["arrays"])
            self.assertGreater(meta["pl_sweeps"], 0)

            # Switch to PL Oscilloscope mode
            bench.configure({"view": "scope", "span": 1024})
            frame2 = bench.tick()
            self.assertIsNotNone(frame2)
            self.assertEqual(bench.snapshot["trig_status"], "TRIG")
            self.assertIsNotNone(bench.snapshot["pl_dpo"])
            blob2, _ = bench.pack_trace()
            jlen2 = struct.unpack_from("<I", blob2, 0)[0]
            meta2 = json.loads(blob2[4 : 4 + jlen2].decode("utf-8"))
            self.assertIn("ch0", meta2["arrays"])
            self.assertIn("pl_dpo", meta2["arrays"])
            # Check time axis spans exact 1024 / 4.9152 GS/s = 208.33 ns across 512 PL columns!
            off_t = 4 + ((jlen2 + 3) & ~3) + meta2["arrays"]["ch0_t"]["offset"]
            len_t = meta2["arrays"]["ch0_t"]["length"]
            t_ns = np.frombuffer(blob2, dtype="<f4", count=len_t, offset=off_t)
            self.assertAlmostEqual(float(t_ns[-1] - t_ns[0]), 1024 * (1e9 / cap.fs) * (511 / 512), delta=1.0)

    def test_cli_pl_bit_parsing_and_tx_safety(self):
        a = parse(["--pl-bit", "sscope_rfsoc4x2.bit", "--dp"])
        self.assertEqual(a.pl_bit, Path("sscope_rfsoc4x2.bit"))
        self.assertFalse(a.allow_tx)
        with self.assertRaises(SystemExit):
            parse(["--pl-bit", "sscope_rfsoc4x2.bit", "--sweep", "10", "50", "--amplitude", "0.2"])
        a_tx = parse(["--pl-bit", "sscope_rfsoc4x2.bit", "--sweep", "10", "80", "--amplitude", "0.2", "--allow-tx"])
        self.assertTrue(a_tx.allow_tx)

    def test_pl_display_encoder_all_modes_diffing_and_dma_driver(self):
        tr = _MockTransport()
        with pl.PlCapture(allow_tx=False, transport=tr) as cap:
            self.assertTrue(cap.has_pl_display)
            enc = pld.PlDisplayEncoder()
            bench = Bench(
                Demo(), (*vna.demo(), "demo"),
                Controls(view="spectrum", waterfall=True, ch_max_hold=(True, False, False, False)),
                render_dp=False,
            )
            bench.tick()
            # 1. Full initial Spectrum+Waterfall frame (64-bit high DDR4 address!)
            fb_hi = 0x0000_0008_1000_0000
            cmd0 = enc.encode_frame(bench.snapshot, fb_phys_addr=fb_hi, pointer=(960, 540), dp_fps=60.0)
            self.assertEqual(int(cmd0[0]) & 0xFF, pld.OP_FRAME_HDR)
            self.assertEqual(int(cmd0[1]), fb_hi & 0xFFFF_FFFF)
            self.assertEqual(int(cmd0[2]), fb_hi >> 32)
            self.assertEqual(int(cmd0[-1]), pld.OP_RENDER)
            done0 = cap.render_display(cmd0)
            self.assertEqual(done0 >> 16, pld.DONE_MAGIC_HI)
            self.assertTrue(bool((done0 >> 15) & 1))

            # 2. Mouse-move-only frame emits ZERO HUD cell diffs (tiny packet!)
            cmd_mv = enc.encode_frame(bench.snapshot, fb_phys_addr=0x1040_0000, pointer=(1020, 480), dp_fps=60.0)
            self.assertLess(cmd_mv.size, cmd0.size // 2)
            cap.render_display(cmd_mv)

            # 3. Scope + Envelope + Math + Cursors, XY, and 2-Port VNA all encode & commit cleanly
            for view, extra in (
                ("scope", {"envelope_mode": True, "math": "ch1-ch2", "cursors": True}),
                ("xy", {}),
                ("network", {}),
            ):
                bench.configure({"view": view, **extra})
                bench.tick()
                cmd = enc.encode_frame(bench.snapshot, fb_phys_addr=0x1080_0000, pointer=(600, 300))
                self.assertEqual(int(cmd[-1]), pld.OP_RENDER)
                done = cap.render_display(cmd)
                self.assertTrue(bool((done >> 15) & 1))

            # 4. Address safety check rejects unaligned/low addresses cleanly
            with self.assertRaises(ValueError):
                enc.encode_frame(bench.snapshot, fb_phys_addr=0x0000_0100)


if __name__ == "__main__":
    unittest.main()
