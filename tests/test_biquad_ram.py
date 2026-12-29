"""Tests for biquad_state_ram.v warm-reset clear interface and optional compilation."""
import os
import shutil
import subprocess
import tempfile
import unittest

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
_RAM_PATH = os.path.join(_ROOT, "rtl", "biquad_state_ram.v")
_FE_PATH = os.path.join(_ROOT, "rtl", "pdm_chain_frontend.v")


class TestBiquadRAM(unittest.TestCase):
    def test_warm_reset_clear_interface_present(self):
        with open(_RAM_PATH, encoding="utf-8") as fh:
            ram_src = fh.read()
        with open(_FE_PATH, encoding="utf-8") as fh:
            fe_src = fh.read()
        self.assertIn("clr_en", ram_src)
        self.assertIn("clr_addr", ram_src)
        self.assertIn("clr_active", fe_src)
        self.assertNotIn("always @(posedge clk or negedge rst_n)\n        mem", ram_src)

    @unittest.skipUnless(shutil.which("iverilog"), "iverilog not installed")
    def test_biquad_state_ram_compiles(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            vvp_out = os.path.join(tmpdir, "ram.vvp")
            res = subprocess.run(["iverilog", "-g2012", "-o", vvp_out, _RAM_PATH], capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, res.stderr)


if __name__ == "__main__":
    unittest.main()
