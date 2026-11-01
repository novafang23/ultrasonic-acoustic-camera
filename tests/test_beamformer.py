import sys, os, unittest, subprocess
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "files"))
from beamformer_model import get_mic_positions, compute_delays, delay_and_sum, FS

class TestBeamformer(unittest.TestCase):
    def test_beamformer_steering_gain(self):
        mics = get_mic_positions(16, radius=0.035)
        target_theta, target_phi = 15.0, 0.0
        delays_target = compute_delays(mics, target_theta, target_phi, fs=FS)

        t = np.arange(1000) / FS
        tone = np.sin(2 * np.pi * 35_000 * t)
        
        pcm_16ch = np.zeros((16, len(t)))
        for m in range(16):
            d = delays_target[m]
            pcm_16ch[m, d:] = tone[:len(t)-d]

        bf_target = delay_and_sum(pcm_16ch, delays_target)
        p_target = np.mean(bf_target**2)

        delays_off = compute_delays(mics, -25.0, 0.0, fs=FS)
        bf_off = delay_and_sum(pcm_16ch, delays_off)
        p_off = np.mean(bf_off**2)

        ratio_db = 10 * np.log10(p_target / max(p_off, 1e-12))
        self.assertGreater(ratio_db, 6.0, f"Beamformer directivity insufficient: {ratio_db:.1f} dB")

    def test_verilog_beamformer_ac_directivity_and_depth(self):
        root = os.path.join(os.path.dirname(__file__), "..")
        res = subprocess.run(["iverilog", "-g2012", "-o", "sim_bf.vvp", "tb_beamformer.v", "das_beamformer.v"],
                             capture_output=True, text=True, cwd=os.path.join(root, "files_2"))
        self.assertEqual(res.returncode, 0, f"iverilog compilation failed: {res.stderr}\n{res.stdout}")
        
        sim = subprocess.run(["vvp", "sim_bf.vvp"], capture_output=True, text=True, cwd=os.path.join(root, "files_2"))
        if os.path.exists(os.path.join(root, "files_2", "sim_bf.vvp")):
            os.remove(os.path.join(root, "files_2", "sim_bf.vvp"))
        self.assertEqual(sim.returncode, 0, f"vvp failed: {sim.stderr}\n{sim.stdout}")
        self.assertIn("BEAMFORMER VERIFICATION: PASS (AC DIRECTIVITY VERIFIED)", sim.stdout)

if __name__ == "__main__":
    unittest.main()
