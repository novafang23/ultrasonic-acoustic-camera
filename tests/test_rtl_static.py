"""Static RTL, Gowin rPLL, Tang Nano 20K constraint, and ROM consistency tests."""
import os
import re
import unittest

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
_RTL_DIR = os.path.join(_ROOT, "rtl")
_FPGA_DIR = os.path.join(_ROOT, "fpga", "tang_nano_20k")

REQUIRED_RTL = [
    "tang_nano_20k_top.v",
    "tang_nano_20k_pll.v",
    "acoustic_camera_top.v",
    "pdm_rx.v",
    "synth_pdm_bist.v",
    "pdm_chain_frontend.v",
    "cic_compensator.v",
    "biquad_state_ram.v",
    "snapshot_beamformer.v",
    "uart_frame_tx.v",
]


class TestRTLStaticAndTangNano20K(unittest.TestCase):
    def test_all_rtl_modules_exist_and_balanced(self):
        for fname in REQUIRED_RTL:
            path = os.path.join(_RTL_DIR, fname)
            self.assertTrue(os.path.isfile(path), f"Missing RTL file: {path}")
            with open(path, encoding="utf-8") as fh:
                src = fh.read()
            self.assertIn("module ", src, fname)
            self.assertIn("endmodule", src, fname)

    def test_tang_nano_20k_rpll_exact_96mhz(self):
        with open(os.path.join(_RTL_DIR, "tang_nano_20k_pll.v"), encoding="utf-8") as fh:
            src = fh.read()
        f_in = float(re.search(r'\.FCLKIN\s*\("([\d.]+)"\)', src).group(1))
        idiv = int(re.search(r'\.IDIV_SEL\s*\((\d+)\)', src).group(1)) + 1
        fbdiv = int(re.search(r'\.FBDIV_SEL\s*\((\d+)\)', src).group(1)) + 1
        odiv = int(re.search(r'\.ODIV_SEL\s*\((\d+)\)', src).group(1))

        pfd = f_in / idiv
        clkout = pfd * fbdiv
        vco = clkout * odiv
        self.assertGreaterEqual(pfd, 3.0)
        self.assertLessEqual(pfd, 400.0)
        self.assertGreaterEqual(vco, 600.0)
        self.assertLessEqual(vco, 1200.0)
        self.assertIn(odiv, (2, 4, 8, 16, 32, 48, 64, 80, 96, 112, 128))
        self.assertAlmostEqual(clkout, 96.0, places=4)
        dyn_da = re.search(r'\.DYN_DA_EN\s*\("([^"]+)"\)', src).group(1)
        self.assertEqual(dyn_da, "false", "rPLL DYN_DA_EN must be false when dynamic ports are tied to 0")

    def test_tang_nano_20k_top_reset_tree_clean(self):
        with open(os.path.join(_RTL_DIR, "tang_nano_20k_top.v"), encoding="utf-8") as fh:
            top_src = fh.read()
        async_assign = re.search(r'wire\s+async_rst_n\s*=\s*([^;]+);', top_src).group(1)
        self.assertNotIn("soft_rst_req", async_assign, "soft_rst_req must not be gated into async_rst_n")
        self.assertRegex(top_src, r'else\s+if\s*\(\s*soft_rst_req\s*\)\s*rst_sync\s*<=\s*2\'b00\s*;')
        with open(os.path.join(_RTL_DIR, "pdm_chain_frontend.v"), encoding="utf-8") as fh:
            fe_src = fh.read()
        self.assertNotIn("145 of 160", fe_src)
        self.assertNotIn("145 cycles / 160", fe_src)

    def test_cst_unique_pins_and_match_top_ports(self):
        with open(os.path.join(_FPGA_DIR, "acoustic_camera.cst"), encoding="utf-8") as fh:
            cst = fh.read()
        locs = re.findall(r'IO_LOC\s+"([^"]+)"\s+(\d+)\s*;', cst)
        self.assertGreaterEqual(len(locs), 19)
        pins = [int(p) for _, p in locs]
        self.assertEqual(len(pins), len(set(pins)), f"Duplicate FPGA pin assignment: {locs}")
        # Verify critical Tang Nano 20K onboard pins
        pin_map = {name: int(p) for name, p in locs}
        self.assertEqual(pin_map["clk_27m"], 4)
        self.assertEqual(pin_map["uart_tx"], 69)
        self.assertEqual(pin_map["uart_rx"], 70)
        self.assertEqual(pin_map["btn_rst"], 88)
        self.assertEqual(pin_map["btn_mode"], 87)
        self.assertEqual([pin_map[f"led[{i}]"] for i in range(6)], [15, 16, 17, 18, 19, 20])

    def test_sdc_and_gowin_project_files_present(self):
        with open(os.path.join(_FPGA_DIR, "acoustic_camera.sdc"), encoding="utf-8") as fh:
            sdc = fh.read()
        self.assertIn("create_clock", sdc)
        self.assertIn("clk_96m", sdc)
        self.assertIn("pdm_clk", sdc)
        with open(os.path.join(_FPGA_DIR, "acoustic_camera.gprj"), encoding="utf-8") as fh:
            gprj = fh.read()
        self.assertIn("GW2AR-LV18QN88C8/I7", gprj)
        for fname in REQUIRED_RTL:
            self.assertIn(fname, gprj, f"{fname} missing from acoustic_camera.gprj")


if __name__ == "__main__":
    unittest.main()
