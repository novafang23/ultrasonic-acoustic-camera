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

from acoustic_camera_gui import (
    SerialFrameReader,
    _apply_colormap_matplotlib_bgr,
    _get_cached_sim_geometry,
    fit_camera_frame,
    interpolate_acoustic_grid,
    poll_serial_frames,
    render_acoustic_overlay,
    send_serial_command,
    simulate_beamformed_db_grid,
)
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

    def test_crosshair_locked_to_thermal_heatmap_peak_across_fov(self):
        roi = project_acoustic_roi(800, 600, cam_hfov_deg=62.0, cam_vfov_deg=48.0, ac_fov_deg=40.0)
        x0, y0, x1, y1 = roi
        roi_h, roi_w = y1 - y0, x1 - x0
        bg = np.zeros((600, 800, 3), dtype=np.uint8)

        for th, ph in [(0.0, 0.0), (10.0, -6.0), (14.0, 10.0), (-18.0, 18.0), (18.0, -18.0), (20.0, -20.0)]:
            grid = simulate_beamformed_db_grid([(th, ph, [35_000.0], 0.25)], fov_deg=40.0, noise_std=0.0, seed=0)
            interp = interpolate_acoustic_grid(grid, (roi_h, roi_w))
            hm_r, hm_c = np.unravel_index(np.argmax(interp), interp.shape)
            hm_x, hm_y = x0 + hm_c, y0 + hm_r
            _, peak_xy = render_acoustic_overlay(bg, grid, roi_box=roi, squelch_db=20.0, show_hud=False)
            px_err = float(np.hypot(peak_xy[0] - hm_x, peak_xy[1] - hm_y))
            self.assertLessEqual(
                px_err, 1.0,
                f"Crosshair drifted {px_err:.2f} px from heatmap peak at ({th}, {ph}): peak={peak_xy} vs hm=({hm_x},{hm_y})",
            )
            est_t, est_p = roi_pixel_to_angles(peak_xy, roi, ac_fov_deg=40.0)
            self.assertLessEqual(float(np.hypot(est_t - th, est_p - ph)), 2.0)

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

    def test_serial_disconnect_guarded_and_sim_geometry_cached(self):
        class BrokenSerial:
            @property
            def in_waiting(self):
                raise OSError("USB device unplugged")

            def write(self, _payload):
                raise OSError("USB device unplugged")

        parser = AcousticFrameParser()
        frames, ok = poll_serial_frames(BrokenSerial(), parser)
        self.assertEqual(frames, [])
        self.assertFalse(ok)
        self.assertFalse(send_serial_command(BrokenSerial(), b"b"))

        # Cached geometry must return identical objects across repeated --sim frames
        g1 = _get_cached_sim_geometry(DEFAULT_ROWS, DEFAULT_COLS, 40.0)
        g2 = _get_cached_sim_geometry(DEFAULT_ROWS, DEFAULT_COLS, 40.0)
        self.assertIs(g1[0], g2[0])
        self.assertIs(g1[1], g2[1])

        # Live serial HUD + disconnect status banner must render cleanly
        bg = np.zeros((480, 640, 3), dtype=np.uint8)
        grid = np.full((11, 11), 35.0)
        comp, _ = render_acoustic_overlay(
            bg, grid, show_hud=True, live_serial=True,
            status_banner="SERIAL DISCONNECTED (COM5)", mode_label="DISCONNECTED",
        )
        self.assertEqual(comp.shape, (480, 640, 3))

    def test_serial_reader_thread_aspect_crop_and_mpl_colormap(self):
        import time
        import warnings

        # 1. Background SerialFrameReader receives frames and handles disconnect cleanly
        grid_u16 = (np.arange(121) * 120 + 2048).astype(np.uint16)
        pkt = pack_acoustic_frame(frame_id=123, grid_121=grid_u16, flags=0x03)

        class FakePort:
            def __init__(self):
                self._chunks = [pkt[:80], pkt[80:]]
                self.written = []
                self.closed = False
                self.fail_next = False

            def set_buffer_size(self, rx_size=None, tx_size=None):
                self.rx_size = rx_size

            @property
            def in_waiting(self):
                if self.fail_next:
                    raise OSError("Simulated USB unplug")
                return len(self._chunks[0]) if self._chunks else 0

            def read(self, n):
                if self.fail_next:
                    raise OSError("Simulated USB unplug")
                if self._chunks:
                    return self._chunks.pop(0)
                time.sleep(0.01)
                return b""

            def write(self, data):
                self.written.append(data)

            def close(self):
                self.closed = True

        ports = []

        def factory(_port, _baud, _timeout):
            if ports:
                raise OSError("Port still unplugged")
            fp = FakePort()
            ports.append(fp)
            return fp

        reader = SerialFrameReader("MOCK_COM", port_factory=factory)
        reader.start()
        try:
            deadline = time.time() + 2.0
            frame, seq = None, 0
            while time.time() < deadline and seq == 0:
                frame, seq, _, _, _ = reader.get_snapshot()
                time.sleep(0.01)
            self.assertIsNotNone(frame)
            self.assertEqual(frame["frame_id"], 123)
            self.assertEqual(ports[0].rx_size, 65536)
            self.assertTrue(reader.send_command(b"b"))
            self.assertEqual(ports[0].written, [b"b"])

            # Trigger disconnect and confirm reader marks disconnected without crashing
            ports[0].fail_next = True
            deadline = time.time() + 2.0
            disc = False
            while time.time() < deadline and not disc:
                _, _, _, _, disc = reader.get_snapshot()
                time.sleep(0.01)
            self.assertTrue(disc)
        finally:
            reader.stop()

        # 2. 16:9 webcam frame center-crops cleanly to 4:3 without stretching
        wide = np.zeros((720, 1280, 3), dtype=np.uint8)
        wide[:, :160] = 255    # outer left strip (cropped out of 960x720 center)
        wide[:, -160:] = 255   # outer right strip (cropped out)
        fitted = fit_camera_frame(wide, 800, 600)
        self.assertEqual(fitted.shape, (600, 800, 3))
        self.assertEqual(int(fitted.max()), 0)

        # 3. Matplotlib colormap fallback uses matplotlib.colormaps without deprecation warning
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            grad = np.arange(256, dtype=np.uint8)[None, :]
            bgr = _apply_colormap_matplotlib_bgr(grad, "inferno")
            self.assertEqual(bgr.shape, (1, 256, 3))
            dep_warns = [w for w in caught if "get_cmap" in str(w.message)]
            self.assertEqual(dep_warns, [], f"Unexpected get_cmap deprecation warning: {dep_warns}")


if __name__ == "__main__":
    unittest.main()
