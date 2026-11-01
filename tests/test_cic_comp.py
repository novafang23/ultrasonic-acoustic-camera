import sys, os, unittest, subprocess
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "files"))
from cic_droop_comp import design_cic_compensator, apply_compensator

class TestCICDroopComp(unittest.TestCase):
    def test_cic_passband_flatness(self):
        coeffs = design_cic_compensator(N=4, R=8, fs=600_000, f_pass=(25_000, 45_000))
        ripple_db = apply_compensator(coeffs, N=4, R=8, fs=600_000, f_pass=(25_000, 45_000))
        self.assertLess(ripple_db, 0.5, f"CIC passband droop exceeds 0.5 dB: {ripple_db:.3f} dB")

    def test_verilog_syntax_and_compilation(self):
        root = os.path.join(os.path.dirname(__file__), "..")
        v_file = os.path.join(root, "files_2", "cic_compensator.v")
        res = subprocess.run(["iverilog", "-g2012", "-o", "comp_test.vvp", v_file],
                             capture_output=True, text=True, cwd=os.path.join(root, "files_2"))
        if os.path.exists(os.path.join(root, "files_2", "comp_test.vvp")):
            os.remove(os.path.join(root, "files_2", "comp_test.vvp"))
        self.assertEqual(res.returncode, 0, f"iverilog failed: {res.stderr}\n{res.stdout}")

if __name__ == "__main__":
    unittest.main()
