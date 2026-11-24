import os
import subprocess
import sys
import tempfile
import unittest
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "host"))
from acoustic_camera_gui import interpolate_acoustic_grid, render_acoustic_overlay
from uart_stream_rx import AcousticFrameParser, pack_acoustic_frame


class TestGUIStream(unittest.TestCase):
    def test_packet_encoding_and_parsing(self):
        parser = AcousticFrameParser()
        test_energy = (np.arange(64) * 100).astype(np.uint16)
        packet = pack_acoustic_frame(frame_id=42, grid_64=test_energy)

        frames = []
        for byte_val in packet:
            f = parser.feed_byte(byte_val)
            if f is not None:
                frames.append(f)

        self.assertEqual(len(frames), 1, "Failed to parse acoustic frame packet")
        decoded_frame = frames[0]
        self.assertEqual(decoded_frame["frame_id"], 42)
        np.testing.assert_array_equal(decoded_frame["energy"], test_energy)

    def test_parser_garbage_resync_and_bad_checksum(self):
        parser = AcousticFrameParser()
        good_grid = (np.arange(64) * 55 + 7).astype(np.uint16)
        bad_pkt = bytearray(pack_acoustic_frame(frame_id=10, grid_64=good_grid))
        bad_pkt[12] ^= 0xFF  # Corrupt payload byte -> checksum mismatch
        good_pkt = pack_acoustic_frame(frame_id=11, grid_64=good_grid)

        stream = bytes(range(25)) + bytes(bad_pkt) + b"\xAA\x55\x00" + good_pkt
        frames = parser.feed_bytes(stream)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0]["frame_id"], 11)
        np.testing.assert_array_equal(frames[0]["energy"], good_grid)

    def test_acoustic_overlay_rendering(self):
        img = np.zeros((240, 320, 3), dtype=np.uint8)
        grid = np.zeros((8, 8))
        grid[2, 3] = 5000.0

        composite, peak = render_acoustic_overlay(img, grid, alpha=0.5)
        self.assertEqual(composite.shape, (240, 320, 3))
        self.assertAlmostEqual(peak[0], int(3 / 7 * 320), delta=10)
        self.assertAlmostEqual(peak[1], int(2 / 7 * 240), delta=10)

    def test_colormap_no_uint8_overflow(self):
        # Monotonic 0..63 ramp across 8x8 grid on black background with alpha=1.0
        img = np.zeros((64, 64, 3), dtype=np.uint8)
        grid = np.arange(64, dtype=float).reshape(8, 8)
        composite, peak = render_acoustic_overlay(img, grid, alpha=1.0, draw_crosshair=False)
        self.assertEqual(peak, (63, 63))

        # Diagonal from cold (0,0) to hot (63,63): Blue monotonic down, Red monotonic up
        diag_b = np.diag(composite[:, :, 0])
        diag_r = np.diag(composite[:, :, 2])
        self.assertEqual(int(diag_b[0]), 255)
        self.assertEqual(int(diag_r[0]), 0)
        self.assertEqual(int(diag_b[-1]), 0)
        self.assertEqual(int(diag_r[-1]), 255)
        self.assertTrue(np.all(np.diff(diag_b.astype(int)) <= 0), f"Blue non-monotonic: {diag_b}")
        self.assertTrue(np.all(np.diff(diag_r.astype(int)) >= 0), f"Red non-monotonic: {diag_r}")

    def test_gui_headless_cli(self):
        root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
        gui_py = os.path.join(root, "host", "acoustic_camera_gui.py")
        with tempfile.TemporaryDirectory() as tmpdir:
            out_png = os.path.join(tmpdir, "overlay_test.png")
            res = subprocess.run(
                [sys.executable, gui_py, "--sim", "--headless-out", out_png],
                capture_output=True, text=True,
            )
            self.assertEqual(res.returncode, 0, f"CLI failed: {res.stderr}\n{res.stdout}")
            self.assertTrue(os.path.exists(out_png), "Headless output PNG was not created")
            self.assertGreater(os.path.getsize(out_png), 1000, "Headless PNG is unexpectedly empty")


if __name__ == "__main__":
    unittest.main()
