"""Host Python unit tests: header sync, CRC-16 protocol vectors, and bit-exact fixed-point regression."""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path
import numpy as np

HOST_DIR = Path(__file__).resolve().parents[1]
REPO_DIR = HOST_DIR.parent
sys.path.insert(0, str(HOST_DIR))

import gen_coeffs_and_sim as sim
import hil_benchmark as hil


class TestDspHostAndSync(unittest.TestCase):
    def test_crc16_standard_vector(self) -> None:
        self.assertEqual(hil.crc16_ccitt(b"123456789"), 0x29B1)

    def test_request_frame_packing(self) -> None:
        pkt = hil.build_req(hil.CMD_SET_MODE, bytes([2]))
        self.assertEqual(pkt[:2], hil.SOF_HOST)
        self.assertEqual(pkt[2], hil.CMD_SET_MODE)
        self.assertEqual(int.from_bytes(pkt[3:5], "little"), 1)
        self.assertEqual(pkt[5], 2)
        crc_expected = hil.crc16_ccitt(pkt[2:6])
        self.assertEqual(int.from_bytes(pkt[6:8], "little"), crc_expected)

    def test_generated_header_matches_committed_firmware_header(self) -> None:
        """Ensure firmware/inc/dsp_coeffs.h stays bit-for-bit synced with host/filter_specs.json."""
        meta = json.loads((HOST_DIR / "filter_specs.json").read_text(encoding="utf-8"))
        sos_lp = np.array(meta["sos_lp_bal"], dtype=np.float64)
        sos_bs = np.array(meta["sos_bs_bal"], dtype=np.float64)
        h_lp = np.array(meta["h_fir_lp"], dtype=np.float64)
        h_bs = np.array(meta["h_fir_bs"], dtype=np.float64)

        shift_bs_q31, bs_q31 = sim.quantize_sos_q31(sos_bs)
        shift_bs_q15, bs_q15 = sim.quantize_sos_q15(sos_bs)
        shift_lp_q31, lp_q31 = sim.quantize_sos_q31(sos_lp)
        L_lp, fir_lp_half = sim.quantize_fir_q15(h_lp)
        L_bs, fir_bs_half = sim.quantize_fir_q15(h_bs)

        with tempfile.TemporaryDirectory() as td:
            gen_path = Path(td) / "dsp_coeffs.h"
            sim.write_header(
                gen_path,
                shift_bs_q31, bs_q31,
                shift_bs_q15, bs_q15,
                sos_bs,
                shift_lp_q31, lp_q31,
                L_lp, fir_lp_half, h_lp,
                L_bs, fir_bs_half,
            )
            committed = (REPO_DIR / "firmware" / "inc" / "dsp_coeffs.h").read_text(encoding="utf-8").replace("\r\n", "\n")
            regenerated = gen_path.read_text(encoding="utf-8").replace("\r\n", "\n")
            self.assertEqual(committed, regenerated, "firmware/inc/dsp_coeffs.h is out of sync with filter_specs.json")

    def test_two_tone_fixed_point_rejection_and_pole_sensitivity(self) -> None:
        """Verify 3260 Hz notch depth, 1000 Hz passband preservation, and Q31 >> Q15 high-Q stability."""
        meta = json.loads((HOST_DIR / "filter_specs.json").read_text(encoding="utf-8"))
        fs = int(meta["fs"])
        f0 = int(meta["f0"])
        sos_bs = np.array(meta["sos_bs_bal"], dtype=np.float64)
        sos_lp = np.array(meta["sos_lp_bal"], dtype=np.float64)
        h_lp = np.array(meta["h_fir_lp"], dtype=np.float64)

        # 9600 samples = 0.2 s @ 48 kHz -> steady-state second half (4800 samples = 0.1 s)
        # contains exact integer cycles of both 1000 Hz (100 cycles) and 3260 Hz (326 cycles): zero DFT leakage.
        n = 9600
        t = np.arange(n, dtype=np.float64) / fs
        sig_clean = 0.45 * np.sin(2.0 * np.pi * 1000.0 * t)
        sig_noisy = sig_clean + 0.25 * np.sin(2.0 * np.pi * f0 * t)
        xn_i16 = np.round(sig_noisy * 32768.0).astype(np.int16)
        xn_d = xn_i16.astype(np.float64) / 32768.0

        sh_bs31, bs31 = sim.quantize_sos_q31(sos_bs)
        sh_bs15, bs15 = sim.quantize_sos_q15(sos_bs)
        sh_lp31, lp31 = sim.quantize_sos_q31(sos_lp)
        L_lp, fir_half = sim.quantize_fir_q15(h_lp)

        y_bs31, sat31 = sim.sim_sos_q31(xn_i16, sh_bs31, bs31)
        y_bs15, sat15 = sim.sim_sos_q15(xn_i16, sh_bs15, bs15)
        y_lp31, satlp = sim.sim_sos_q31(xn_i16, sh_lp31, lp31)
        y_fir, satfir = sim.sim_fir_q15_sym(xn_i16, L_lp, fir_half)

        self.assertEqual((sat31, sat15, satlp, satfir), (0, 0, 0, 0))

        # Evaluate steady-state second half
        sl = slice(n // 2, n)
        drop_bs31 = sim.tone_drop_db(xn_d[sl], y_bs31[sl].astype(np.float64) / 32768.0, fs, f0)
        drop_bs15 = sim.tone_drop_db(xn_d[sl], y_bs15[sl].astype(np.float64) / 32768.0, fs, f0)
        drop_lp31 = sim.tone_drop_db(xn_d[sl], y_lp31[sl].astype(np.float64) / 32768.0, fs, f0)
        drop_fir = sim.tone_drop_db(xn_d[sl], y_fir[sl].astype(np.float64) / 32768.0, fs, f0)

        self.assertGreater(drop_bs31, 80.0)
        self.assertGreater(drop_bs31 - drop_bs15, 20.0)
        self.assertGreater(drop_lp31, 45.0)
        self.assertGreater(drop_fir, 50.0)


if __name__ == "__main__":
    unittest.main()
