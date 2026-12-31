"""Tests for the 3-tap zero-DSP CIC droop compensator (Python math + optional RTL sim)."""
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
import numpy as np

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(_ROOT, "dsp"))

import pdm_chain_sim as S
from cic_droop_comp import apply_compensator, cic_compensate_fixed, design_cic_compensator


class TestCICDroopComp(unittest.TestCase):
    def test_cic_passband_flatness(self):
        coeffs = design_cic_compensator(N=4, R=8, fs=600_000, f_pass=(25_000, 45_000))
        self.assertEqual(coeffs, {"h0": -11, "h1": 86, "h2": -11, "shift": 6})
        ripple_db = apply_compensator(coeffs, N=4, R=8, fs=600_000, f_pass=(25_000, 45_000))
        self.assertLess(ripple_db, 0.05, f"CIC passband ripple exceeds 0.05 dB: {ripple_db:.4f} dB")

    def test_fixed_point_saturation_and_dc_unity(self):
        # DC step of 1000 settles to exact 1000 (unity DC gain: (-11 + 86 - 11)/64 = 1)
        out = cic_compensate_fixed(np.full(16, 1000, dtype=np.int64))
        self.assertEqual(int(out[-1]), 1000)
        # Extreme full-scale alternating input must saturate cleanly to [-8192, 8191]
        hi_alt = np.array([8191 if i % 2 == 0 else -8192 for i in range(16)], dtype=np.int64)
        out_alt = cic_compensate_fixed(hi_alt)
        self.assertTrue(np.all(out_alt <= 8191) and np.all(out_alt >= -8192))

    @unittest.skipUnless(shutil.which("iverilog") and shutil.which("vvp"), "iverilog/vvp not installed")
    def test_verilog_frontend_comp_bit_exact(self):
        rtl_dir = os.path.join(_ROOT, "rtl")
        sim_dir = os.path.join(_ROOT, "sim")
        nb = 4000
        ns = nb // 8
        qb = S.quantize_sos(S.design(("butter", 2)))
        bits_list, cic_list, pcm_list = [], [], []
        for m in range(16):
            b, _ = S.sigma_delta_2nd(S.make_input(nb, S.TONES, seed=200 + m))
            c = S.cic_decimate(b, 4)
            y, sats = S.biquad_fixed(cic_compensate_fixed(c), qb)
            self.assertEqual(sats, 0)
            bits_list.append(b)
            cic_list.append(c)
            pcm_list.append(y)

        with tempfile.TemporaryDirectory() as tmpdir:
            with open(os.path.join(tmpdir, "pdm16.hex"), "w", encoding="utf-8") as f:
                for n in range(nb):
                    w = sum((1 if bits_list[m][n] > 0 else 0) << m for m in range(16))
                    f.write(f"{w:04x}\n")
            with open(os.path.join(tmpdir, "exp_cic0.hex"), "w", encoding="utf-8") as f:
                f.writelines(f"{int(v) & 0x3FFF:04x}\n" for v in cic_list[0])
            with open(os.path.join(tmpdir, "exp_pcm.hex"), "w", encoding="utf-8") as f:
                for k in range(ns):
                    for m in range(16):
                        f.write(f"{int(pcm_list[m][k]) & 0x3FFFF:05x}\n")

            vvp_bin = os.path.join(tmpdir, "sim_comp.vvp")
            comp = subprocess.run(
                [
                    "iverilog", "-g2012",
                    "-Ptb_frontend.ENABLE_CIC_COMP=1",
                    f"-Ptb_frontend.NB={nb}",
                    "-o", vvp_bin,
                    os.path.join(sim_dir, "tb_frontend.v"),
                    os.path.join(rtl_dir, "pdm_chain_frontend.v"),
                    os.path.join(rtl_dir, "biquad_state_ram.v"),
                    os.path.join(rtl_dir, "cic_compensator.v"),
                ],
                capture_output=True, text=True,
            )
            self.assertEqual(comp.returncode, 0, comp.stderr)
            sim = subprocess.run(["vvp", vvp_bin], capture_output=True, text=True, cwd=tmpdir)
            self.assertNotIn("Not enough words", sim.stdout + sim.stderr)
            self.assertIn("RESULT: PASS (bit-exact)", sim.stdout, sim.stdout)


if __name__ == "__main__":
    unittest.main()
