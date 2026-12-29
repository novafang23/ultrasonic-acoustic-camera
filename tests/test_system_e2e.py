"""End-to-end verification: PDM -> CIC -> Comp -> Biquad -> Snapshot 11x11 -> CRC-16 UART v2 -> GUI."""
import math
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
import numpy as np

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(_ROOT, "dsp"))
sys.path.insert(0, os.path.join(_ROOT, "host"))

import pdm_chain_sim as S
from acoustic_camera_gui import render_acoustic_overlay
from beamformer_model import (
    DEFAULT_COLS,
    DEFAULT_FOV_DEG,
    DEFAULT_ROWS,
    SPEED_OF_SOUND,
    compute_grid_delay_table,
    get_mic_positions,
    grid_angles,
    snapshot_beamform_frame,
)
from camera_cal import project_acoustic_roi, roi_pixel_to_angles
from cic_droop_comp import cic_compensate_fixed
from uart_stream_rx import FRAME_SIZE, AcousticFrameParser, pack_acoustic_frame


class TestSystemE2E(unittest.TestCase):
    def test_bit_exact_python_e2e_pdm_to_crc16_uart_to_gui(self):
        target_theta, target_phi = 12.0, -8.0
        nb = 2800
        mics = get_mic_positions(16)
        t = np.arange(nb) / S.FS_PDM
        rng = np.random.default_rng(77)
        source = 0.28 * np.sin(2.0 * np.pi * 35_000.0 * t) + 0.20 * np.sin(2.0 * np.pi * 3_000.0 * t)

        u = np.array([
            math.sin(math.radians(target_theta)) * math.cos(math.radians(target_phi)),
            math.sin(math.radians(target_phi)),
            math.cos(math.radians(target_theta)) * math.cos(math.radians(target_phi)),
        ])
        adv_sec = (mics @ u) / SPEED_OF_SOUND
        lag_pdm = np.round((np.max(adv_sec) - adv_sec) * S.FS_PDM).astype(int)

        qb = S.quantize_sos(S.design(("butter", 2)))
        pcm_16 = []
        for m in range(16):
            lag = int(lag_pdm[m])
            sig = np.zeros(nb, dtype=np.float64)
            if lag < nb:
                sig[lag:] = source[: nb - lag]
            sig += rng.normal(0.0, 0.015, nb)
            bits, _ = S.sigma_delta_2nd(sig)
            cic = S.cic_decimate(bits, 4)
            comp = cic_compensate_fixed(cic)
            pcm, sats = S.biquad_fixed(comp, qb)
            self.assertEqual(sats, 0)
            pcm_16.append(pcm)
        pcm_16 = np.array(pcm_16, dtype=np.int64)[:, 150:]  # Skip biquad warmup

        table = compute_grid_delay_table(mics, DEFAULT_ROWS, DEFAULT_COLS, DEFAULT_FOV_DEG)
        energies_u16, _ = snapshot_beamform_frame(pcm_16, table, max_delay=64, integrate_len=128)
        pkt = pack_acoustic_frame(frame_id=7, grid_121=energies_u16, flags=0x01)
        self.assertEqual(len(pkt), FRAME_SIZE)

        parser = AcousticFrameParser()
        frames = parser.feed_bytes(pkt)
        self.assertEqual(len(frames), 1)
        grid_db = frames[0]["db"].reshape(DEFAULT_ROWS, DEFAULT_COLS)

        roi = project_acoustic_roi(800, 600, 62.0, 48.0, DEFAULT_FOV_DEG)
        bg = np.zeros((600, 800, 3), dtype=np.uint8)
        comp_img, peak_xy = render_acoustic_overlay(bg, grid_db, roi_box=roi, squelch_db=20.0, show_hud=True)
        est_t, est_p = roi_pixel_to_angles(peak_xy, roi, DEFAULT_FOV_DEG)

        self.assertEqual(comp_img.shape, (600, 800, 3))
        self.assertLessEqual(abs(est_t - target_theta), 2.5, f"Azimuth miss: {est_t} vs {target_theta}")
        self.assertLessEqual(abs(est_p - target_phi), 2.5, f"Elevation miss: {est_p} vs {target_phi}")

    @unittest.skipUnless(shutil.which("iverilog") and shutil.which("vvp"), "iverilog/vvp not installed")
    def test_verilog_full_e2e_ddr_pdm_to_uart_crc16(self):
        rtl_dir = os.path.join(_ROOT, "rtl")
        sim_dir = os.path.join(_ROOT, "sim")
        target_theta, target_phi = 12.0, -8.0
        nb = 16000
        mics = get_mic_positions(16)
        t = np.arange(nb) / S.FS_PDM
        rng = np.random.default_rng(77)
        source = 0.28 * np.sin(2.0 * np.pi * 35_000.0 * t) + 0.20 * np.sin(2.0 * np.pi * 3_000.0 * t)
        u = np.array([
            math.sin(math.radians(target_theta)) * math.cos(math.radians(target_phi)),
            math.sin(math.radians(target_phi)),
            math.cos(math.radians(target_theta)) * math.cos(math.radians(target_phi)),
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
            bits_16[m], _ = S.sigma_delta_2nd(sig)

        with tempfile.TemporaryDirectory() as tmpdir:
            with open(os.path.join(tmpdir, "e2e_pdm16.hex"), "w", encoding="utf-8") as f:
                for n in range(nb):
                    w = sum((1 if bits_16[m, n] > 0 else 0) << m for m in range(16))
                    f.write(f"{w:04x}\n")
            shutil.copy(os.path.join(rtl_dir, "delay_rom.hex"), os.path.join(tmpdir, "delay_rom.hex"))
            vvp_bin = os.path.join(tmpdir, "sim_e2e.vvp")
            rtl_srcs = [
                os.path.join(sim_dir, "tb_system_e2e.v"),
                os.path.join(rtl_dir, "acoustic_camera_top.v"),
                os.path.join(rtl_dir, "pdm_rx.v"),
                os.path.join(rtl_dir, "synth_pdm_bist.v"),
                os.path.join(rtl_dir, "pdm_chain_frontend.v"),
                os.path.join(rtl_dir, "biquad_state_ram.v"),
                os.path.join(rtl_dir, "cic_compensator.v"),
                os.path.join(rtl_dir, "snapshot_beamformer.v"),
                os.path.join(rtl_dir, "uart_frame_tx.v"),
            ]
            comp = subprocess.run(["iverilog", "-g2012", "-o", vvp_bin] + rtl_srcs, capture_output=True, text=True)
            self.assertEqual(comp.returncode, 0, comp.stderr)
            sim = subprocess.run(["vvp", vvp_bin], capture_output=True, text=True, cwd=tmpdir)
            self.assertIn("E2E_RESULT=PASS", sim.stdout, sim.stdout)

            with open(os.path.join(tmpdir, "e2e_uart_rx.hex"), encoding="utf-8") as fh:
                raw_bytes = bytes(int(ln.strip(), 16) for ln in fh if ln.strip())
            self.assertEqual(len(raw_bytes), FRAME_SIZE)
            frames = AcousticFrameParser().feed_bytes(raw_bytes)
            self.assertEqual(len(frames), 1)
            grid_db = frames[0]["db"].reshape(DEFAULT_ROWS, DEFAULT_COLS)
            tg, pg = grid_angles(DEFAULT_ROWS, DEFAULT_COLS, DEFAULT_FOV_DEG)
            pr, pc = np.unravel_index(np.argmax(grid_db), grid_db.shape)
            self.assertLessEqual(abs(float(tg[pc]) - target_theta), 4.0)
            self.assertLessEqual(abs(float(pg[pr]) - target_phi), 4.0)


if __name__ == "__main__":
    unittest.main()
