import os, subprocess, unittest

class TestBiquadRAM(unittest.TestCase):
    def test_biquad_state_ram_verilog_exists(self):
        root = os.path.join(os.path.dirname(__file__), "..")
        ram_file = os.path.join(root, "files_2", "biquad_state_ram.v")
        self.assertTrue(os.path.exists(ram_file), "biquad_state_ram.v does not exist")
        res = subprocess.run(["iverilog", "-g2012", "-o", "ram_test.vvp", ram_file],
                             capture_output=True, text=True, cwd=os.path.join(root, "files_2"))
        if os.path.exists(os.path.join(root, "files_2", "ram_test.vvp")):
            os.remove(os.path.join(root, "files_2", "ram_test.vvp"))
        self.assertEqual(res.returncode, 0, f"iverilog failed on biquad_state_ram.v: {res.stderr}")

if __name__ == "__main__":
    unittest.main()
