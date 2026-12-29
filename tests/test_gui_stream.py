"""Tests for Protocol v2 CRC-16 streaming parser, FOV calibration, and squelched GUI overlay."""
import os
import subprocess
import sys
import tempfile
import unittest
import numpy as np

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(_ROOT, "dsp"))
sys.path.insert(0, os.path.join(_ROOT, "host"))

from acoustic_camera_gui import render_acoustic_overlay, simulate_beamformed_db_grid
from beamformer_model import (
    DEFAULT_COLS,
    DEFAULT_ROWS,
    FS,
    compute_grid_delay_table,
    decode_log2_u16_db,
    get_mic_positions,
    grid_angles,
    simulate_wavefront_continuous,
    snapshot_beamform_frame,
)
from camera_cal import project_acoustic_roi, roi_pixel_to_angles
from uart_stream_rx import FRAME_SIZE, AcousticFrameParser, crc16_ccitt, pack_acoustic_frame


class TestGUIStream(unittest.TestCase):
    def test_crc16_known_vector_and_v2_roundtrip(self):
        # Standard CRC-16/CCITT-FALSE check value for ASCII "123456789" is 0x29B1
        self.assertEqual(crc16_ccitt(b"123456789"), 0x29B1)

        parser = AcousticFrameParser()
        grid = (np.arange(121) * 180).astype(np.uint16)
        pkt = pack_acoustic_frame(frame_id=42, grid_121=grid, flags=0x05)
        self.assertEqual(len(pkt), FRAME_SIZE)

        frames = []
        for b in pkt:
            f = parser.feed_byte(b)
            if f is not None:
                frames.append(f)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0]["frame_id"], 42)
        self.assertTrue(frames[0]["flags"]["cic_comp"])
        self.assertFalse(frames[0]["flags"]["swap_lr"])
        self.assertTrue(frames[0]["flags"]["bist"])
        np.testing.assert_array_equal(frames[0]["energy"], grid)

    def test_sliding_window_resync_with_embedded_header(self):
        parser = AcousticFrameParser()
        good_grid = (np.arange(121) * 100 + 4096).astype(np.uint16)
        good_pkt = pack_acoustic_frame(frame_id=99, grid_121=good_grid, flags=0x01)
        # Inject a corrupted fake frame whose payload starts immediately before a REAL packet
        fake_prefix = b"\xAA\x55\xAA\x55\x2B\x01\x01\x00" + b"\x11" * 10
        stream = bytes(range(30)) + fake_prefix + good_pkt
        frames = parser.feed_bytes(stream)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0]["frame_id"], 99)
        np.testing.assert_array_equal(frames[0]["energy"], good_grid)
        self.assertGreaterEqual(parser.crc_errors, 1)

    def test_squelch_keeps_background_transparent(self):
        bg = np.full((240, 320, 3), (33, 44, 55), dtype=np.uint8)
        quiet_grid = np.full((11, 11), 10.0)
        comp, _ = render_acoustic_overlay(bg, quiet_grid, squelch_db=25.0, show_hud=False)
        np.testing.assert_array_equal(comp, bg)

    def test_roi_projection_and_subpixel_peak(self):
        roi = project_acoustic_roi(800, 600, cam_hfov_deg=62.0, cam_vfov_deg=48.0, ac_fov_deg=40.0)
        self.assertLess(roi[2] - roi[0], 800)
        self.assertLess(roi[3] - roi[1], 600)
        bg = np.zeros((600, 800, 3), dtype=np.uint8)
        grid = np.full((11, 11), 20.0)
        grid[5, 5] = 60.0  # Exact center (0, 0)
        _, peak = render_acoustic_overlay(bg, grid, roi_box=roi, squelch_db=25.0, show_hud=True)
        est_t, est_p = roi_pixel_to_angles(peak, roi, ac_fov_deg=40.0)
        self.assertAlmostEqual(est_t, 0.0, delta=0.5)
        self.assertAlmostEqual(est_p, 0.0, delta=0.5)

    def test_simulate_beamformed_db_grid_matches_snapshot_and_wide_fov(self):
        sources = [(12.0, -8.0, [35_000.0], 0.25)]
        grid_db = simulate_beamformed_db_grid(sources, fov_deg=40.0, noise_std=0.0, seed=0)
        self.assertEqual(grid_db.shape, (DEFAULT_ROWS, DEFAULT_COLS))
        self.assertTrue(np.all(np.isfinite(grid_db)))

        tg, pg = grid_angles(DEFAULT_ROWS, DEFAULT_COLS, 40.0)
        pr, pc = np.unravel_index(np.argmax(grid_db), grid_db.shape)
        self.assertLessEqual(abs(float(tg[pc]) - 12.0), 2.5)
        self.assertLessEqual(abs(float(pg[pr]) - (-8.0)), 2.5)

        mics = get_mic_positions(16)
        delay_table = compute_grid_delay_table(mics, rows=DEFAULT_ROWS, cols=DEFAULT_COLS, fov_deg=40.0, fs=FS)
        arr = 0.25 * simulate_wavefront_continuous(mics, 12.0, -8.0, [35_000.0], 192, fs=FS, noise_std=0.0, seed=0)
        arr_q = np.clip(np.round(arr * 32768.0), -131072, 131071).astype(np.int64)
        exp_u16, _ = snapshot_beamform_frame(arr_q, delay_table, max_delay=64, integrate_len=128)
        exp_db = decode_log2_u16_db(exp_u16).reshape(DEFAULT_ROWS, DEFAULT_COLS)
        np.testing.assert_array_equal(grid_db, exp_db)

        for wide_fov in (90.0, 150.0):
            wide_db = simulate_beamformed_db_grid(sources, fov_deg=wide_fov, noise_std=0.0, seed=0)
            self.assertEqual(wide_db.shape, (DEFAULT_ROWS, DEFAULT_COLS))
            self.assertTrue(np.all(np.isfinite(wide_db)))

    def test_gui_headless_cli(self):
        gui_py = os.path.join(_ROOT, "host", "acoustic_camera_gui.py")
        with tempfile.TemporaryDirectory() as tmpdir:
            out_png = os.path.join(tmpdir, "overlay.png")
            res = subprocess.run(
                [sys.executable, gui_py, "--sim", "--sim-broadband", "--headless-out", out_png],
                capture_output=True, text=True,
            )
            self.assertEqual(res.returncode, 0, f"{res.stderr}\n{res.stdout}")
            self.assertGreater(os.path.getsize(out_png), 5000)


if __name__ == "__main__":
    unittest.main()
