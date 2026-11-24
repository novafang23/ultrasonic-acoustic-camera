import os
import subprocess
import sys
import tempfile
import unittest
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "files"))
from beamformer_model import (
    DEFAULT_FOV_DEG,
    FS,
    compute_delays,
    compute_grid_delay_table,
    delay_and_sum,
    get_mic_positions,
    grid_angles,
    simulate_array_wavefront,
)


class TestBeamformer(unittest.TestCase):
    def test_beamformer_steering_gain(self):
        mics = get_mic_positions(16, radius=0.035)
        target_theta, target_phi = 15.0, -10.0

        t = np.arange(1000) / FS
        tone = np.sin(2 * np.pi * 35_000 * t)
        pcm_16ch = simulate_array_wavefront(mics, target_theta, target_phi, tone, fs=FS)

        delays_target = compute_delays(mics, target_theta, target_phi, fs=FS)
        bf_target = delay_and_sum(pcm_16ch, delays_target)
        p_target = np.mean(bf_target[150:] ** 2)

        delays_off = compute_delays(mics, -18.0, 15.0, fs=FS)
        bf_off = delay_and_sum(pcm_16ch, delays_off)
        p_off = np.mean(bf_off[150:] ** 2)

        ratio_db = 10 * np.log10(p_target / max(p_off, 1e-12))
        self.assertGreater(ratio_db, 10.0, f"Beamformer directivity insufficient: {ratio_db:.1f} dB")

        # Verify 8x8 grid over 40 deg FOV fits 7-bit delay limit and localizes across FOV
        table = compute_grid_delay_table(mics, rows=8, cols=8, fov_deg=DEFAULT_FOV_DEG, fs=FS)
        self.assertEqual(table.shape, (64, 16))
        self.assertTrue(np.all(table >= 0) and np.all(table < 128))
        tg, pg = grid_angles(rows=8, cols=8, fov_deg=DEFAULT_FOV_DEG)
        for tgt_t, tgt_p in [(0.0, 0.0), (15.0, -10.0), (-15.0, 10.0)]:
            arr = simulate_array_wavefront(mics, tgt_t, tgt_p, tone[:500], fs=FS)
            grid = np.array([np.mean(delay_and_sum(arr, d)[150:] ** 2) for d in table]).reshape(8, 8)
            r, c = np.unravel_index(np.argmax(grid), grid.shape)
            self.assertLessEqual(abs(float(tg[c]) - tgt_t), 6.0)
            self.assertLessEqual(abs(float(pg[r]) - tgt_p), 6.0)

    def test_verilog_beamformer_ac_directivity_and_depth(self):
        root = os.path.join(os.path.dirname(__file__), "..")
        files2 = os.path.join(root, "files_2")
        with tempfile.TemporaryDirectory() as tmpdir:
            vvp_bin = os.path.join(tmpdir, "sim_bf.vvp")
            res = subprocess.run(
                [
                    "iverilog", "-g2012", "-o", vvp_bin,
                    os.path.join(files2, "tb_beamformer.v"),
                    os.path.join(files2, "das_beamformer.v"),
                ],
                capture_output=True, text=True,
            )
            self.assertEqual(res.returncode, 0, f"iverilog compilation failed: {res.stderr}\n{res.stdout}")

            sim = subprocess.run(["vvp", vvp_bin], capture_output=True, text=True)
            self.assertEqual(sim.returncode, 0, f"vvp failed: {sim.stderr}\n{sim.stdout}")
            self.assertIn("BEAMFORMER VERIFICATION: PASS (AC DIRECTIVITY VERIFIED)", sim.stdout, sim.stdout)


if __name__ == "__main__":
    unittest.main()
