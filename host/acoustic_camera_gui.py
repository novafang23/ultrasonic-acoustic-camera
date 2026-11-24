#!/usr/bin/env python3
"""
Acoustic Camera GUI & Video Overlay Pipeline.
Blends 8x8 ultrasonic beamformed sound energy onto optical video frames.
Supports live FPGA serial streaming (--port) and physics-based simulation (--sim).
"""
import argparse
import os
import sys
import time
import numpy as np

_HOST_DIR = os.path.dirname(os.path.abspath(__file__))
_FILES_DIR = os.path.join(_HOST_DIR, "..", "files")
if _FILES_DIR not in sys.path:
    sys.path.insert(0, _FILES_DIR)

from uart_stream_rx import AcousticFrameParser


def interpolate_acoustic_grid(grid_8x8: np.ndarray, target_shape=(480, 640)) -> np.ndarray:
    """Interpolates an 8x8 acoustic energy grid to (H, W) using pure NumPy bilinear interpolation."""
    grid_8x8 = np.asarray(grid_8x8, dtype=float).reshape(8, 8)
    h, w = target_shape
    y_coords = np.linspace(0, 7, h)
    x_coords = np.linspace(0, 7, w)

    y0 = np.floor(y_coords).astype(int)
    y1 = np.clip(y0 + 1, 0, 7)
    x0 = np.floor(x_coords).astype(int)
    x1 = np.clip(x0 + 1, 0, 7)

    wy = (y_coords - y0)[:, None]
    wx = (x_coords - x0)[None, :]

    top = (1 - wx) * grid_8x8[y0[:, None], x0[None, :]] + wx * grid_8x8[y0[:, None], x1[None, :]]
    bottom = (1 - wx) * grid_8x8[y1[:, None], x0[None, :]] + wx * grid_8x8[y1[:, None], x1[None, :]]
    return (1 - wy) * top + wy * bottom


def draw_reticle(frame_bgr: np.ndarray, peak_xy, radius: int = 16):
    """Draws a crisp crosshair reticle at peak_xy purely in NumPy."""
    px, py = int(peak_xy[0]), int(peak_xy[1])
    h, w = frame_bgr.shape[:2]
    color = np.array([255, 255, 255], dtype=np.uint8)
    y_lo, y_hi = max(0, py - 1), min(h, py + 2)
    x_lo, x_hi = max(0, px - 1), min(w, px + 2)
    x_span_lo, x_span_hi = max(0, px - radius), min(w, px + radius + 1)
    y_span_lo, y_span_hi = max(0, py - radius), min(h, py + radius + 1)
    frame_bgr[y_lo:y_hi, x_span_lo:x_span_hi] = color
    frame_bgr[y_span_lo:y_span_hi, x_lo:x_hi] = color


def render_acoustic_overlay(
    optical_frame_bgr: np.ndarray,
    grid_8x8: np.ndarray,
    alpha: float = 0.5,
    draw_crosshair: bool = False,
):
    """Blends an 8x8 acoustic heatmap onto an optical BGR video frame.

    Returns: (composite_image, peak_coords)
    """
    h, w = optical_frame_bgr.shape[:2]
    interp_energy = interpolate_acoustic_grid(grid_8x8, (h, w))

    min_e, max_e = np.min(interp_energy), np.max(interp_energy)
    if max_e > min_e:
        norm_e = ((interp_energy - min_e) / (max_e - min_e) * 255.0).astype(np.uint8)
    else:
        norm_e = np.zeros((h, w), dtype=np.uint8)

    # Signed int32 arithmetic prevents uint8 wrap-around overflow in 2*norm_e
    norm_i = norm_e.astype(np.int32)
    heatmap_bgr = np.zeros((h, w, 3), dtype=np.uint8)
    heatmap_bgr[:, :, 0] = np.clip(255 - 2 * norm_i, 0, 255).astype(np.uint8)                 # Blue
    heatmap_bgr[:, :, 1] = np.clip(255 - 2 * np.abs(norm_i - 128), 0, 255).astype(np.uint8)   # Green
    heatmap_bgr[:, :, 2] = np.clip(2 * norm_i - 255, 0, 255).astype(np.uint8)                 # Red

    blended = optical_frame_bgr.astype(np.float32) * (1.0 - alpha) + heatmap_bgr.astype(np.float32) * alpha
    composite = np.clip(blended, 0, 255).astype(np.uint8)

    peak_y, peak_x = np.unravel_index(np.argmax(interp_energy), interp_energy.shape)
    peak_xy = (int(peak_x), int(peak_y))
    if draw_crosshair:
        draw_reticle(composite, peak_xy)
    return composite, peak_xy


def make_synthetic_canvas(width: int = 640, height: int = 480) -> np.ndarray:
    """Generates a clean calibrated FOV grid backdrop when no webcam is attached."""
    canvas = np.full((height, width, 3), 24, dtype=np.uint8)
    canvas[::40, :, :] = 48
    canvas[:, ::40, :] = 48
    canvas[height // 2 - 1 : height // 2 + 1, :, :] = 70
    canvas[:, width // 2 - 1 : width // 2 + 1, :] = 70
    return canvas


def simulate_beamformed_grid(theta_deg: float, phi_deg: float, fov_deg: float = 40.0) -> np.ndarray:
    """Simulates a true 16-mic circular array 35 kHz ultrasonic response across the 8x8 FOV."""
    from beamformer_model import (
        FS,
        compute_grid_delay_table,
        delay_and_sum,
        get_mic_positions,
        simulate_array_wavefront,
    )

    mics = get_mic_positions(16)
    delay_table = compute_grid_delay_table(mics, rows=8, cols=8, fov_deg=fov_deg, fs=FS)
    t = np.arange(260) / FS
    tone = np.sin(2.0 * np.pi * 35_000.0 * t)
    arr = simulate_array_wavefront(mics, theta_deg, phi_deg, tone, fs=FS)
    grid = np.zeros(64, dtype=np.float64)
    for idx, delays in enumerate(delay_table):
        steered = delay_and_sum(arr, delays)
        grid[idx] = np.mean(steered[80:] ** 2)
    return grid.reshape(8, 8)


def save_image(path: str, img_bgr: np.ndarray):
    try:
        import cv2
        ok = cv2.imwrite(path, img_bgr)
        if ok:
            return
    except ImportError:
        pass
    from PIL import Image
    Image.fromarray(img_bgr[:, :, ::-1]).save(path)


def pixel_to_angles(peak_xy, width: int, height: int, fov_deg: float = 40.0):
    px, py = peak_xy
    theta = (px / max(width - 1, 1) - 0.5) * fov_deg
    phi = (0.5 - py / max(height - 1, 1)) * fov_deg
    return theta, phi


def main(argv=None):
    ap = argparse.ArgumentParser(description="Ultrasonic Acoustic Camera Visualizer")
    ap.add_argument("--sim", action="store_true", help="Run built-in 16-mic ultrasonic physics simulator")
    ap.add_argument("--port", type=str, default=None, help="Serial port (e.g. COM4 or /dev/ttyUSB0)")
    ap.add_argument("--baud", type=int, default=921600, help="UART baud rate (default: 921600)")
    ap.add_argument("--camera", type=int, default=0, help="OpenCV webcam index (-1 to disable)")
    ap.add_argument("--width", type=int, default=640, help="Frame width")
    ap.add_argument("--height", type=int, default=480, help="Frame height")
    ap.add_argument("--alpha", type=float, default=0.5, help="Heatmap blend alpha")
    ap.add_argument("--fov", type=float, default=40.0, help="Camera FOV in degrees")
    ap.add_argument("--sim-theta", type=float, default=None, help="Fixed azimuth angle for --sim")
    ap.add_argument("--sim-phi", type=float, default=None, help="Fixed elevation angle for --sim")
    ap.add_argument("--headless-out", type=str, default=None, help="Render one frame to PNG and exit")
    args = ap.parse_args(argv)

    if not args.sim and not args.port:
        args.sim = True

    if args.headless_out:
        theta = 15.0 if args.sim_theta is None else args.sim_theta
        phi = -10.0 if args.sim_phi is None else args.sim_phi
        grid = simulate_beamformed_grid(theta, phi, fov_deg=args.fov)
        bg = make_synthetic_canvas(args.width, args.height)
        out_img, peak = render_acoustic_overlay(bg, grid, alpha=args.alpha, draw_crosshair=True)
        save_image(args.headless_out, out_img)
        est_t, est_p = pixel_to_angles(peak, args.width, args.height, args.fov)
        print(f"Saved headless acoustic overlay to {args.headless_out} (peak={peak}, est=({est_t:+.1f}deg, {est_p:+.1f}deg))")
        return 0

    import cv2

    cap = None
    if args.camera >= 0:
        cap = cv2.VideoCapture(args.camera)
        if not cap.isOpened():
            cap.release()
            cap = None

    ser = None
    parser = AcousticFrameParser()
    if args.port:
        import serial
        ser = serial.Serial(args.port, args.baud, timeout=0.02)

    latest_grid = np.zeros((8, 8), dtype=np.float64)
    latest_frame_id = 0
    t0 = time.time()

    try:
        while True:
            if cap is not None:
                ok, cam_frame = cap.read()
                if ok:
                    bg = cv2.resize(cam_frame, (args.width, args.height))
                else:
                    bg = make_synthetic_canvas(args.width, args.height)
            else:
                bg = make_synthetic_canvas(args.width, args.height)

            if args.port and ser is not None:
                waiting = ser.in_waiting
                if waiting > 0:
                    frames = parser.feed_bytes(ser.read(waiting))
                    if frames:
                        latest_grid = frames[-1]["energy"].reshape(8, 8)
                        latest_frame_id = frames[-1]["frame_id"]
            else:
                elapsed = time.time() - t0
                theta = (16.0 * np.sin(elapsed * 1.1)) if args.sim_theta is None else args.sim_theta
                phi = (12.0 * np.cos(elapsed * 0.8)) if args.sim_phi is None else args.sim_phi
                latest_grid = simulate_beamformed_grid(theta, phi, fov_deg=args.fov)
                latest_frame_id += 1

            composite, peak = render_acoustic_overlay(bg, latest_grid, alpha=args.alpha, draw_crosshair=True)
            est_t, est_p = pixel_to_angles(peak, args.width, args.height, args.fov)
            hud = f"Frame #{latest_frame_id} | Peak: theta={est_t:+.1f} deg, phi={est_p:+.1f} deg"
            cv2.putText(composite, hud, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            cv2.imshow("Ultrasonic Acoustic Camera (press Q or ESC to quit)", composite)

            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q"), ord("Q")):
                break
    finally:
        if cap is not None:
            cap.release()
        if ser is not None:
            ser.close()
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
