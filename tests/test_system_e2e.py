import os
import shutil
import subprocess
import sys
import tempfile
import unittest
import numpy as np

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(_ROOT, "files"))
sys.path.insert(0, os.path.join(_ROOT, "host"))

import pdm_chain_sim as S
from acoustic_camera_gui import render_acoustic_overlay
from beamformer_model import DEFAULT_FOV_DEG, SPEED_OF_SOUND, get_mic_positions, grid_angles
from uart_stream_rx import AcousticFrameParser


class TestSystemE2E(unittest.TestCase):
    def test_full_pdm_ddr_to_uart_to_heatmap_localization(self):
        files2 = os.path.join(_ROOT, "files_2")
        target_theta = 15.0
        target_phi = -10.0
        nb = 20000

        # Constant-envelope 35 kHz ultrasonic source + 3 kHz out-of-band interferer at (+15, -10) deg
        mics = get_mic_positions(16)
        t = np.arange(nb) / S.FS_PDM
        rng = np.random.default_rng(77)
        source = 0.35 * np.sin(2.0 * np.pi * 35_000.0 * t) + 0.20 * np.sin(2.0 * np.pi * 3_000.0 * t)

        u = np.array([
            np.sin(np.radians(target_theta)) * np.cos(np.radians(target_phi)),
            np.sin(np.radians(target_phi)),
            np.cos(np.radians(target_theta)) * np.cos(np.radians(target_phi)),
        ])
        adv_sec = (mics @ u) / SPEED_OF_SOUND
        lag_pdm = np.round((np.max(adv_sec) - adv_sec) * S.FS_PDM).astype(int)

        bits_16 = np.empty((16, nb), dtype=np.int64)
        for m in range(16):
            lag = int(lag_pdm[m])
            sig = np.zeros(nb, dtype=np.float64)
            if lag < nb:
                sig[lag:] = source[: nb - lag]
            sig += rng.normal(0.0, 0.015, nb)
            b, _ = S.sigma_delta_2nd(sig)
            bits_16[m] = b

        with tempfile.TemporaryDirectory() as tmpdir:
            pdm_hex = os.path.join(tmpdir, "e2e_pdm16.hex")
            with open(pdm_hex, "w") as f:
                for n in range(nb):
                    w = sum((1 if bits_16[m, n] > 0 else 0) << m for m in range(16))
                    f.write(f"{w:04x}\n")

            shutil.copy(os.path.join(files2, "delay_rom.hex"), os.path.join(tmpdir, "delay_rom.hex"))

            vvp_bin = os.path.join(tmpdir, "sim_e2e.vvp")
            rtl_srcs = [
                os.path.join(files2, "tb_system_e2e.v"),
                os.path.join(files2, "acoustic_camera_top.v"),
                os.path.join(files2, "pdm_rx.v"),
                os.path.join(files2, "pdm_chain_frontend.v"),
                os.path.join(files2, "biquad_state_ram.v"),
                os.path.join(files2, "cic_compensator.v"),
                os.path.join(files2, "das_beamformer.v"),
                os.path.join(files2, "beamformer_grid.v"),
                os.path.join(files2, "uart_frame_tx.v"),
            ]
            comp = subprocess.run(["iverilog", "-g2012", "-o", vvp_bin] + rtl_srcs, capture_output=True, text=True)
            self.assertEqual(comp.returncode, 0, f"iverilog failed:\n{comp.stderr}\n{comp.stdout}")

            sim = subprocess.run(["vvp", vvp_bin], capture_output=True, text=True, cwd=tmpdir)
            self.assertEqual(sim.returncode, 0, f"vvp failed:\n{sim.stderr}\n{sim.stdout}")
            self.assertIn("E2E_RESULT=PASS", sim.stdout, sim.stdout)

            rx_hex = os.path.join(tmpdir, "e2e_uart_rx.hex")
            with open(rx_hex, "r") as f:
                raw_bytes = bytes(int(line.strip(), 16) for line in f if line.strip())

            self.assertEqual(len(raw_bytes), 136)
            parser = AcousticFrameParser()
            frames = parser.feed_bytes(raw_bytes)
            self.assertEqual(len(frames), 1, f"UART checksum/header parse failed: {raw_bytes[:12].hex()}")
            self.assertEqual(frames[0]["frame_id"], 0)

            grid = frames[0]["energy"].reshape(8, 8).astype(np.float64)
            peak_r, peak_c = np.unravel_index(np.argmax(grid), grid.shape)
            theta_grid, phi_grid = grid_angles(rows=8, cols=8, fov_deg=DEFAULT_FOV_DEG)
            est_theta = float(theta_grid[peak_c])
            est_phi = float(phi_grid[peak_r])

            contrast = float(np.max(grid) / max(np.median(grid), 1.0))
            self.assertGreater(contrast, 3.0, f"Weak acoustic hotspot contrast={contrast:.2f}\n{grid}")
            self.assertLessEqual(abs(est_theta - target_theta), 6.0, f"Azimuth miss: got {est_theta}, exp {target_theta}")
            self.assertLessEqual(abs(est_phi - target_phi), 6.0, f"Elevation miss: got {est_phi}, exp {target_phi}")

            # Verify GUI overlay renders from real RTL UART frame cleanly
            bg = np.zeros((240, 320, 3), dtype=np.uint8)
            comp_img, peak_xy = render_acoustic_overlay(bg, grid, alpha=0.5, draw_crosshair=True)
            self.assertEqual(comp_img.shape, (240, 320, 3))
            self.assertTrue(0 <= peak_xy[0] < 320 and 0 <= peak_xy[1] < 240)


if __name__ == "__main__":
    unittest.main()
