import sys, os, unittest
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "host"))
from uart_stream_rx import pack_acoustic_frame, AcousticFrameParser
from acoustic_camera_gui import interpolate_acoustic_grid, render_acoustic_overlay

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

    def test_acoustic_overlay_rendering(self):
        # Create a synthetic optical image (black)
        img = np.zeros((240, 320, 3), dtype=np.uint8)
        # 8x8 grid with a hot spot at (row 2, col 3)
        grid = np.zeros((8, 8))
        grid[2, 3] = 5000.0

        composite, peak = render_acoustic_overlay(img, grid, alpha=0.5)
        self.assertEqual(composite.shape, (240, 320, 3))
        # Expected peak in 320x240 image: x ~ 3/7 * 320 ~ 137, y ~ 2/7 * 240 ~ 68
        self.assertAlmostEqual(peak[0], int(3 / 7 * 320), delta=10)
        self.assertAlmostEqual(peak[1], int(2 / 7 * 240), delta=10)

if __name__ == "__main__":
    unittest.main()
