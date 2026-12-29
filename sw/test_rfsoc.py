# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
"""Offline sScope hardware contract tests. No PYNQ or bitstream required."""

import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import MagicMock, Mock, patch

import numpy as np

if __package__:
    from . import rfsoc
else:
    import rfsoc


class HostTests(unittest.TestCase):
    def test_external_frontend_disabled_before_open(self):
        driver = Mock()
        host = driver.load.return_value
        host.app_id = "na0"
        host.app = {"config": {"program_lo_on_setup": True}}
        host.sample_rate_hz = 4_915_200_000
        host.samples_per_beat, host.max_probe_samples, host.max_capture_samples = 16, 8192, 65536

        def port(name):
            return dict(stream="na0." + name, mode="real", mixer="bypass",
                        interface=dict(sampling_rate_mhz=4915.2))

        host.config = {"rfdc": dict(
            driver="rfdc_rfsoc4x2", adc_sample_bits=14,
            adc_ports=dict(ADC_A=port("rx1_q"), ADC_B=port("rx1_i"),
                           ADC_C=port("rx0_q"), ADC_D=port("rx0_i")),
            dac_ports=dict(DAC_A=port("tx_q"), DAC_B=port("tx_i")))}
        rfsoc._host(driver, MagicMock())
        self.assertIs(host.app["config"]["program_lo_on_setup"], False)
        self.assertIs(host.app["config"]["program_duc_on_setup"], False)
        host.open_overlay.assert_not_called()


class CaptureTests(unittest.TestCase):
    def setUp(self):
        self.driver = Mock()
        self.host = self.driver.load.return_value
        self.hw = self.host.open_overlay.return_value
        self.hw.host = self.host
        self.host.samples_per_beat = 16
        self.host.instruction_packet.side_effect = lambda name, **kw: (name, kw)
        self.hw.abort_capture.return_value = {"stop_error": None}
        self.hw.status_fields.return_value = dict(
            running=False, packet_error=False, command_error=False, stream_error=False,
            probe_loaded=True, source_lease_expired=True)
        self.result = dict(
            capture_id="record",
            geometry=dict(layout="sample_interleaved_rx0_iq_rx1_iq", dtype="<i2",
                          adc_significant_bits=14, samples=8192, sample_rate_hz=rfsoc.Capture.fs),
            core_status=dict(done=True, capture_only=True))
        self.hw.trigger_capture.return_value = self.result
        self.raw = np.tile(np.array([8191, -8192, 543, -4], "<i2"), 8192).tobytes()
        self.hw.drain_capture.side_effect = lambda *a, **kw: (
            b for b in [self.raw[:4096], self.raw[4096:]])

        def drain(stream, on_chunk):
            offset = 0
            for data in stream:
                on_chunk("rx", offset, data)
                offset += len(data)

        self.driver.capture_offload.read_chunk_stream.side_effect = drain
        self.driver.pack_waveform_words.side_effect = lambda samples, **kw: samples
        for name, value in (("_runtime", self.driver), ("_host", self.host)):
            p = patch.object(rfsoc, name, return_value=value)
            p.start()
            self.addCleanup(p.stop)

    def open(self, **kwargs):
        return rfsoc.Capture("package", "runtime", size=8192, **kwargs)

    def commands(self):
        return [c.args[0][0] for c in self.hw._send_packet.call_args_list]

    def probes(self):
        return [c.args[0] for c in self.driver.pack_waveform_words.call_args_list]

    def test_receive_only(self):
        cap = self.open()
        self.host.open_overlay.assert_not_called()
        with cap:
            with self.assertRaises(PermissionError):
                cap.tone(0, 42, 0.1)
            data = cap.read()
            self.assertEqual((data.dtype, data.shape), (np.int16, (4, 8192)))
            np.testing.assert_array_equal(data.T, np.tile([-16, 2172, -32768, 32764], (8192, 1)))
        self.assertEqual(self.commands(), ["load_probe"])
        self.assertFalse(self.probes()[0].any())
        self.hw.prepare_capture.assert_called_once()
        self.hw._arm_receive_set.assert_not_called()
        self.assertEqual(self.hw.abort_capture.call_count, 2)
        with self.assertRaises(RuntimeError):
            cap.read()

    def test_opt_in_tones(self):
        self.result["core_status"]["capture_only"] = False
        with self.open(allow_tx=True) as cap:
            for dac in (0, 1):
                self.assertEqual(cap.tone(dac, 2048, 0.5).shape, (4, 8192))
                tone, zero = self.probes()[-2:]
                expected = np.tile([16383.5, 0, -16383.5, 0], 2048)
                np.testing.assert_allclose(tone, expected * (1 if dac else 1j), atol=1e-7)
                self.assertFalse(zero.any())
                self.assertEqual(self.commands()[-3:], ["load_probe", "configure", "source_start"])
        self.assertEqual(self.hw._arm_receive_set.call_count, 2)

    def test_failed_tone_flushes_zero(self):
        self.hw.trigger_capture.side_effect = TimeoutError
        with self.assertRaises(TimeoutError), self.open(allow_tx=True) as cap:
            cap.tone(0, 300, 0.1)
        self.assertFalse(self.probes()[-1].any())
        self.assertEqual(self.commands()[-1], "source_start")
        self.hw.abort_capture.assert_called()
        self.driver.capture_offload.REGISTRY.discard_all.assert_called()

    def test_failed_zero_beat_is_visible(self):
        self.hw.status_fields.return_value["stream_error"] = True
        with self.assertRaisesRegex(RuntimeError, "zero replay failed"), self.open(allow_tx=True) as cap:
            cap.tone(0, 10, 0.2)
        self.assertFalse(self.probes()[-1].any())

    def test_failed_stop_is_visible(self):
        self.hw.abort_capture.return_value = {"stop_error": "DMA failed"}
        with self.assertRaisesRegex(RuntimeError, "DMA failed"), self.open():
            self.fail("unexpected startup")
        self.assertEqual(self.commands(), [])

    def test_bad_capture_is_discarded(self):
        for self.raw in [self.raw[:-1], np.full(4 * 8192, 8192, "<i2").tobytes()]:
            with self.assertRaises(RuntimeError), self.open() as cap:
                cap.read()
        self.assertEqual(self.driver.capture_offload.REGISTRY.discard_all.call_count, 2)

    def test_bad_parameters_never_arm(self):
        for size in [0, 2048, 8192.0, 65537]:
            with self.assertRaises(ValueError):
                rfsoc.Capture("package", "runtime", size=size)
        with self.assertRaises(TypeError):
            self.open(allow_tx="false")
        with self.open(allow_tx=True) as cap:
            for args in [(2, 10, 1), (0, 0, 1), (1, 4096, 1), (0, 2.5, 1),
                         (1, 1, 1.1), (0, 1, 0), (0, 1, np.nan)]:
                with self.assertRaises(ValueError):
                    cap.tone(*args)
        self.assertEqual(self.commands(), ["load_probe"])


class SyncBindingTests(unittest.TestCase):
    def _setup_radio(self):
        import rfdc_binding
        return rfdc_binding

    def _make_site(self, root, init_body):
        site = root / "site"
        pkg = site / "xrfdc"
        pkg.mkdir(parents=True)
        (pkg / "__init__.py").write_text(init_body)
        (pkg / "xrfdc_functions.c").write_text("// stub\n")
        (pkg / "libxrfdc.so").write_bytes(b"ELF-stub")
        return site, pkg

    def test_native_pynq4_mts_autodetect_skips_private_dir(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            site, _ = self._make_site(
                root,
                "class RFdc:\n    def mts_adc(self): return 0\n    def mts_dac(self): return 0\n",
            )
            binding_dir = root / "driver"
            with patch.dict(os.environ, {}, clear=False), \
                 patch.dict(sys.modules, {}, clear=False), \
                 patch.object(sys, "path", [str(site), *sys.path]):
                os.environ.pop("ORU_RFDC_BINDING", None)
                sys.modules.pop("xrfdc", None)
                result = rfsoc.require_sync(binding_dir)
                self.assertEqual(result["status"], "PASS")
                self.assertIs(result["private"], False)
                self.assertNotIn("ORU_RFDC_BINDING", os.environ)
                self.assertFalse(binding_dir.exists())

    def test_pynq3_fallback_in_process_without_mixed_import(self):
        rb = self._setup_radio()
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            site, pkg = self._make_site(root, "class RFdc:\n    pass\n")
            fake_base = {name: rb.digest(pkg / name) for name in rb.BASE}
            binding_dir = root / "driver"

            def fake_patch(cmd, **kw):
                (binding_dir / "xrfdc" / "__init__.py").write_text(
                    "class RFdc:\n    def mts_adc(self): return 0\n    def mts_dac(self): return 0\n"
                )

            with patch.dict(rb.BASE, fake_base, clear=True), \
                 patch.object(rb.subprocess, "run", side_effect=fake_patch), \
                 patch.dict(os.environ, {}, clear=False), \
                 patch.dict(sys.modules, {}, clear=False), \
                 patch.object(sys, "path", [str(site), *sys.path]):
                os.environ.pop("ORU_RFDC_BINDING", None)
                sys.modules.pop("xrfdc", None)
                result = rfsoc.require_sync(binding_dir)
                self.assertEqual(result["status"], "PASS")
                self.assertIs(result["private"], True)
                self.assertEqual(os.environ["ORU_RFDC_BINDING"], str(binding_dir.resolve()))
                self.assertEqual(Path(result["module"]).resolve(),
                                 (binding_dir / "xrfdc/__init__.py").resolve())
                # Repeated call stays idempotent and does not duplicate sys.path[0].
                path_len = len(sys.path)
                self.assertEqual(rfsoc.require_sync(binding_dir)["status"], "PASS")
                self.assertEqual(len(sys.path), path_len)

                # Simulate SD card swap to PYNQ 4.0.0 with stale ORU_RFDC_BINDING: must fail closed.
                (pkg / "__init__.py").write_text(
                    "class RFdc:\n    def mts_adc(self): return 0\n    def mts_dac(self): return 0\n"
                )
                with self.assertRaisesRegex(AssertionError, "RFDC_MTS_BASE_MISMATCH"):
                    rfsoc.require_sync()

    def test_unknown_xrfdc_without_mts_fails_closed(self):
        rb = self._setup_radio()
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            site, _ = self._make_site(root, "class RFdc:\n    pass\n")
            with patch.dict(os.environ, {}, clear=False), \
                 patch.dict(sys.modules, {}, clear=False), \
                 patch.object(sys, "path", [str(site), *sys.path]):
                os.environ.pop("ORU_RFDC_BINDING", None)
                sys.modules.pop("xrfdc", None)
                with self.assertRaisesRegex(AssertionError, "RFDC_MTS_BASE_MISMATCH"):
                    rfsoc.require_sync(root / "driver")
                with self.assertRaisesRegex(RuntimeError, "RFDC_MTS_CAPABILITY_MISSING"):
                    rb.require_mts()


if __name__ == "__main__":
    unittest.main()
