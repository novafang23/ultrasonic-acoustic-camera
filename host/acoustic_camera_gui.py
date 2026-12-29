#!/usr/bin/env python3
"""
Fluke-ii900-Style Ultrasonic Acoustic Camera Visualizer & Live Tang Nano 20K Host GUI.

Features:
  - Protocol v2 CRC-16 streaming parser (11x11 Mitchell log2-dB, >108 dB dynamic range)
  - Intensity-proportional smoothstep alpha + noise-floor squelch (transparent background!)
  - Bicubic interpolation + 2D parabolic sub-pixel peak localization (< 1 deg precision)
  - Perceptually uniform colormaps (INFERNO default, TURBO, PLASMA, JET) + dB colorbar
  - Pinhole optical-to-acoustic FOV projection border
  - Live interactive hotkeys: Q/ESC quit, S save PNG, C cycle colormap,
    [ / ] dynamic range, - / + squelch, B toggle FPGA BIST, L toggle L/R swap, R reset FPGA
"""
import argparse
import os
import sys
import time
import numpy as np

_HOST_DIR = os.path.dirname(os.path.abspath(__file__))
_DSP_DIR = os.path.abspath(os.path.join(_HOST_DIR, "..", "dsp"))
if _HOST_DIR not in sys.path:
    sys.path.insert(0, _HOST_DIR)
if _DSP_DIR not in sys.path:
    sys.path.insert(0, _DSP_DIR)

from beamformer_model import (
    DEFAULT_COLS,
    DEFAULT_FOV_DEG,
    DEFAULT_ROWS,
    FS,
    compute_grid_delay_table,
    decode_log2_u16_db,
    delay_and_sum,
    get_mic_positions,
    mitchell_log2_u16_vec,
    simulate_wavefront_continuous,
)
from camera_cal import project_acoustic_roi, roi_pixel_to_angles
from uart_stream_rx import AcousticFrameParser

COLORMAPS = ["inferno", "turbo", "plasma", "jet"]


def _catmull_rom_1d(arr, new_len, axis):
    """Pure-NumPy cubic Catmull-Rom interpolation fallback when cv2 is unavailable."""
    arr = np.asarray(arr, dtype=np.float64)
    if axis == 1:
        return _catmull_rom_1d(arr.T, new_len, axis=0).T
    n = arr.shape[0]
    t_all = np.linspace(0.0, n - 1, new_len)
    i1 = np.clip(np.floor(t_all).astype(int), 0, n - 1)
    u = (t_all - i1)[:, None]
    i0 = np.clip(i1 - 1, 0, n - 1)
    i2 = np.clip(i1 + 1, 0, n - 1)
    i3 = np.clip(i1 + 2, 0, n - 1)
    p0, p1, p2, p3 = arr[i0], arr[i1], arr[i2], arr[i3]
    u2 = u * u
    u3 = u2 * u
    return 0.5 * (
        (2.0 * p1)
        + (-p0 + p2) * u
        + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * u2
        + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * u3
    )


def interpolate_acoustic_grid(grid_2d: np.ndarray, target_shape=(480, 640)) -> np.ndarray:
    """Bicubically upsample an 11x11 (or arbitrary 2D) acoustic dB grid to (H, W)."""
    grid = np.asarray(grid_2d, dtype=np.float64)
    if grid.ndim == 1:
        side = int(round(np.sqrt(grid.size)))
        grid = grid.reshape(side, side)
    h, w = target_shape
    try:
        import cv2
        # Align pixel centers smoothly using resize
        up = cv2.resize(grid.astype(np.float32), (w, h), interpolation=cv2.INTER_CUBIC)
        return up.astype(np.float64)
    except ImportError:
        tmp = _catmull_rom_1d(grid, h, axis=0)
        return _catmull_rom_1d(tmp, w, axis=1)


def _apply_colormap_bgr(norm_u8: np.ndarray, cmap_name: str = "inferno") -> np.ndarray:
    """Map uint8 [0..255] intensity to BGR image using cv2 or matplotlib fallback."""
    cmap_name = cmap_name.lower()
    try:
        import cv2
        lut_map = {
            "inferno": cv2.COLORMAP_INFERNO,
            "turbo": cv2.COLORMAP_TURBO,
            "plasma": cv2.COLORMAP_PLASMA,
            "jet": cv2.COLORMAP_JET,
        }
        return cv2.applyColorMap(norm_u8, lut_map.get(cmap_name, cv2.COLORMAP_INFERNO))
    except Exception:
        import matplotlib.cm as cm
        mpl_cmap = cm.get_cmap(cmap_name if cmap_name in COLORMAPS else "inferno")
        rgba = mpl_cmap(norm_u8.astype(np.float64) / 255.0)
        rgb_u8 = np.clip(rgba[:, :, :3] * 255.0, 0, 255).astype(np.uint8)
        return rgb_u8[:, :, ::-1].copy()


def estimate_subpixel_peak(grid_2d: np.ndarray, roi_box):
    """Estimate sub-pixel peak location (px, py) via 2D parabolic fit on the native grid."""
    rows, cols = grid_2d.shape
    pr, pc = np.unravel_index(np.argmax(grid_2d), grid_2d.shape)

    dr = 0.0
    if 0 < pr < rows - 1:
        y0, y1, y2 = grid_2d[pr - 1, pc], grid_2d[pr, pc], grid_2d[pr + 1, pc]
        denom = y0 - 2.0 * y1 + y2
        if abs(denom) > 1e-9:
            dr = float(np.clip(0.5 * (y0 - y2) / denom, -0.5, 0.5))

    dc = 0.0
    if 0 < pc < cols - 1:
        x0, x1, x2 = grid_2d[pr, pc - 1], grid_2d[pr, pc], grid_2d[pr, pc + 1]
        denom = x0 - 2.0 * x1 + x2
        if abs(denom) > 1e-9:
            dc = float(np.clip(0.5 * (x0 - x2) / denom, -0.5, 0.5))

    x0, y0, x1, y1 = roi_box
    px = x0 + ((pc + dc) / max(cols - 1, 1)) * (x1 - x0 - 1)
    py = y0 + ((pr + dr) / max(rows - 1, 1)) * (y1 - y0 - 1)
    return (int(round(px)), int(round(py))), float(px), float(py)


def draw_reticle(frame_bgr: np.ndarray, peak_xy, radius: int = 16, color=(255, 255, 255)):
    """Draw a sharp crosshair reticle + ring around peak_xy."""
    px, py = int(peak_xy[0]), int(peak_xy[1])
    h, w = frame_bgr.shape[:2]
    try:
        import cv2
        cv2.circle(frame_bgr, (px, py), radius - 4, (15, 23, 42), 3, cv2.LINE_AA)
        cv2.circle(frame_bgr, (px, py), radius - 4, color, 1, cv2.LINE_AA)
        cv2.line(frame_bgr, (px - radius, py), (px - 5, py), color, 2, cv2.LINE_AA)
        cv2.line(frame_bgr, (px + 5, py), (px + radius, py), color, 2, cv2.LINE_AA)
        cv2.line(frame_bgr, (px, py - radius), (px, py - 5), color, 2, cv2.LINE_AA)
        cv2.line(frame_bgr, (px, py + 5), (px, py + radius), color, 2, cv2.LINE_AA)
    except ImportError:
        c = np.array(color, dtype=np.uint8)
        frame_bgr[max(0, py - 1) : min(h, py + 2), max(0, px - radius) : min(w, px + radius + 1)] = c
        frame_bgr[max(0, py - radius) : min(h, py + radius + 1), max(0, px - 1) : min(w, px + 2)] = c


def draw_colorbar_and_hud(
    img: np.ndarray,
    roi_box,
    vmin_db: float,
    vmax_db: float,
    peak_db: float,
    peak_xy,
    ac_fov_deg: float,
    cmap_name: str,
    active: bool,
    fps: float = 0.0,
    frame_id: int = 0,
    flags: dict = None,
    crc_errors: int = 0,
    mode_label: str = "SIM",
):
    """Render clean industrial acoustic-camera HUD: FOV frame, dB colorbar, and telemetry bar."""
    h, w = img.shape[:2]
    x0, y0, x1, y1 = roi_box
    est_t, est_p = roi_pixel_to_angles(peak_xy, roi_box, ac_fov_deg=ac_fov_deg)

    # Colorbar gradient (right side)
    cb_w = 16
    cb_h = min(220, h - 110)
    cb_x = w - cb_w - 52
    cb_y = (h - cb_h) // 2
    grad = np.linspace(255, 0, cb_h, dtype=np.uint8)[:, None]
    grad_img = _apply_colormap_bgr(np.repeat(grad, cb_w, axis=1), cmap_name)
    img[cb_y : cb_y + cb_h, cb_x : cb_x + cb_w] = grad_img

    try:
        import cv2
        # Semi-transparent top telemetry bar (BGR slate navy #0f172a = (42, 23, 15))
        bar = img.copy()
        cv2.rectangle(bar, (0, 0), (w, 34), (42, 23, 15), -1)
        cv2.rectangle(bar, (0, h - 26), (w, h), (42, 23, 15), -1)
        cv2.addWeighted(bar, 0.78, img, 0.22, 0, img)

        # Acoustic FOV corner brackets
        br = 18
        col_fov = (184, 163, 148)
        for cx, cy, sx, sy in [(x0, y0, 1, 1), (x1 - 1, y0, -1, 1), (x0, y1 - 1, 1, -1), (x1 - 1, y1 - 1, -1, -1)]:
            cv2.line(img, (cx, cy), (cx + sx * br, cy), col_fov, 1, cv2.LINE_AA)
            cv2.line(img, (cx, cy), (cx, cy + sy * br), col_fov, 1, cv2.LINE_AA)
        cv2.putText(img, f"{ac_fov_deg:.0f}x{ac_fov_deg:.0f} deg Acoustic FOV", (x0 + 6, y0 + 16),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (225, 213, 203), 1, cv2.LINE_AA)

        # Colorbar border + ticks
        cv2.rectangle(img, (cb_x - 1, cb_y - 1), (cb_x + cb_w, cb_y + cb_h), (225, 213, 203), 1)
        cv2.putText(img, f"{vmax_db:4.0f}", (cb_x + cb_w + 6, cb_y + 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.40, (252, 250, 248), 1, cv2.LINE_AA)
        cv2.putText(img, f"{0.5*(vmax_db+vmin_db):4.0f}", (cb_x + cb_w + 6, cb_y + cb_h // 2 + 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (225, 213, 203), 1, cv2.LINE_AA)
        cv2.putText(img, f"{vmin_db:4.0f}", (cb_x + cb_w + 6, cb_y + cb_h),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.40, (225, 213, 203), 1, cv2.LINE_AA)
        cv2.putText(img, "dB", (cb_x + 1, cb_y - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.40, (252, 250, 248), 1, cv2.LINE_AA)

        # Top HUD text
        if active:
            top_txt = f"{mode_label} | #{frame_id:04d} | PEAK {peak_db:5.1f} dB @ ({est_t:+5.1f}, {est_p:+5.1f}) deg"
        else:
            top_txt = f"{mode_label} | #{frame_id:04d} | BELOW SQUELCH (peak {peak_db:4.1f} dB)"
        cv2.putText(img, top_txt, (12, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (252, 250, 248), 1, cv2.LINE_AA)
        if fps > 0:
            cv2.putText(img, f"{fps:4.1f} FPS", (w - 86, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (248, 189, 56), 1, cv2.LINE_AA)

        # Bottom status bar
        flg_str = ""
        if flags:
            flg_str = f"COMP:{int(flags.get('cic_comp', 0))} SWAP:{int(flags.get('swap_lr', 0))} BIST:{int(flags.get('bist', 0))} | "
        bot_txt = f"{flg_str}CMAP:{cmap_name.upper()} | CRC_ERR:{crc_errors} | Q:Quit  S:Save  C:Map  [/]:DR  -/+:Squelch"
        cv2.putText(img, bot_txt, (12, h - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (225, 213, 203), 1, cv2.LINE_AA)
    except Exception:
        pass


def render_acoustic_overlay(
    optical_frame_bgr: np.ndarray,
    grid_db: np.ndarray,
    max_alpha: float = 0.78,
    dynamic_range_db: float = 10.0,
    squelch_db: float = 20.0,
    cmap_name: str = "inferno",
    roi_box=None,
    draw_crosshair: bool = True,
    show_hud: bool = False,
    ac_fov_deg: float = DEFAULT_FOV_DEG,
    fps: float = 0.0,
    frame_id: int = 0,
    flags: dict = None,
    crc_errors: int = 0,
    mode_label: str = "SIM",
):
    """Overlay a dB acoustic energy grid onto optical_frame_bgr with transparent noise floor.

    Pixels below `max(squelch_db, peak_db - dynamic_range_db)` have alpha == 0.0 so the
    underlying webcam scene remains sharp and unwashed.
    Returns (composite_bgr, peak_xy).
    """
    h, w = optical_frame_bgr.shape[:2]
    grid = np.asarray(grid_db, dtype=np.float64)
    if grid.ndim == 1:
        side = int(round(np.sqrt(grid.size)))
        grid = grid.reshape(side, side)

    if roi_box is None:
        roi_box = (0, 0, w, h)
    x0, y0, x1, y1 = roi_box
    roi_h, roi_w = max(1, y1 - y0), max(1, x1 - x0)

    peak_db = float(np.max(grid))
    active = peak_db >= squelch_db
    vmin_db = max(squelch_db, peak_db - dynamic_range_db)
    vmax_db = max(vmin_db + 1.0, peak_db)

    composite = optical_frame_bgr.copy()
    peak_xy, _, _ = estimate_subpixel_peak(grid, roi_box)

    if active:
        interp_db = interpolate_acoustic_grid(grid, (roi_h, roi_w))
        t = np.clip((interp_db - vmin_db) / (vmax_db - vmin_db), 0.0, 1.0)
        # Smoothstep alpha ramp: completely transparent at 0, crisp hotspot at peak
        alpha_map = (t * t * (3.0 - 2.0 * t)) * max_alpha
        norm_u8 = np.clip(t * 255.0, 0, 255).astype(np.uint8)
        heat_bgr = _apply_colormap_bgr(norm_u8, cmap_name=cmap_name)

        bg_roi = composite[y0:y1, x0:x1].astype(np.float32)
        a3 = alpha_map[:, :, None].astype(np.float32)
        blended = bg_roi * (1.0 - a3) + heat_bgr.astype(np.float32) * a3
        composite[y0:y1, x0:x1] = np.clip(blended, 0, 255).astype(np.uint8)

        if draw_crosshair:
            draw_reticle(composite, peak_xy)

    if show_hud:
        draw_colorbar_and_hud(
            composite, roi_box, vmin_db, vmax_db, peak_db, peak_xy,
            ac_fov_deg=ac_fov_deg, cmap_name=cmap_name, active=active,
            fps=fps, frame_id=frame_id, flags=flags, crc_errors=crc_errors, mode_label=mode_label,
        )
    return composite, peak_xy


def make_synthetic_canvas(width: int = 800, height: int = 600) -> np.ndarray:
    """Create a realistic dark optical bench scene with subtle calibration reticle."""
    y_grad = np.linspace(22, 42, height, dtype=np.float32)[:, None]
    x_grad = np.linspace(0, 14, width, dtype=np.float32)[None, :]
    base = y_grad + x_grad
    canvas = np.zeros((height, width, 3), dtype=np.uint8)
    canvas[:, :, 0] = np.clip(base * 1.15, 0, 255).astype(np.uint8)
    canvas[:, :, 1] = np.clip(base * 1.00, 0, 255).astype(np.uint8)
    canvas[:, :, 2] = np.clip(base * 0.90, 0, 255).astype(np.uint8)
    # Subtle pneumatic pipe / manifold silhouette for demo visual context
    canvas[int(height * 0.62) : int(height * 0.70), :, :] = np.clip(
        canvas[int(height * 0.62) : int(height * 0.70), :, :].astype(np.int32) + 28, 0, 255
    ).astype(np.uint8)
    canvas[::50, :, :] = np.clip(canvas[::50, :, :].astype(np.int32) + 12, 0, 255).astype(np.uint8)
    canvas[:, ::50, :] = np.clip(canvas[:, ::50, :].astype(np.int32) + 12, 0, 255).astype(np.uint8)
    return canvas


def simulate_beamformed_db_grid(
    sources,
    fov_deg: float = DEFAULT_FOV_DEG,
    rows: int = DEFAULT_ROWS,
    cols: int = DEFAULT_COLS,
    noise_std: float = 0.015,
    seed: int = 0,
) -> np.ndarray:
    """Simulate true continuous-time 16-mic Vogel spiral response using exact Mitchell log2 dB.

    `sources`: list of (theta_deg, phi_deg, freqs_hz, amplitude_scale) tuples.
    """
    mics = get_mic_positions(16)
    delay_table = compute_grid_delay_table(mics, rows=rows, cols=cols, fov_deg=fov_deg, fs=FS)
    integrate_len = 128
    max_delay = max(64, int(np.max(delay_table)))
    n_samp = max_delay + integrate_len
    arr = np.zeros((16, n_samp), dtype=np.float64)
    for i, (th, ph, freqs, amp) in enumerate(sources):
        arr += amp * simulate_wavefront_continuous(
            mics, th, ph, freqs, n_samp, fs=FS, noise_std=0.0, seed=seed + i
        )
    if noise_std > 0.0:
        rng = np.random.default_rng(seed)
        arr += rng.normal(0.0, noise_std, size=arr.shape)

    # Scale realistic amplitude into hardware 18-bit PCM counts (FS ~ 65536) -> mean_power
    arr_q = np.clip(np.round(arr * 32768.0), -131072, 131071).astype(np.int64)
    powers = np.zeros(rows * cols, dtype=np.int64)
    for idx, delays in enumerate(delay_table):
        max_d = int(np.max(delays))
        steered = delay_and_sum(arr_q, delays)
        # delay_and_sum index j corresponds to input sample s = j + max_d;
        # align every pixel to the exact same snapshot window s in [max_delay, max_delay + integrate_len).
        start = max_delay - max_d
        bs_18 = np.clip(steered[start : start + integrate_len].astype(np.int64) >> 4, -131072, 131071)
        powers[idx] = min(int(np.sum(bs_18 * bs_18)) >> 7, (1 << 36) - 1)
    codes = mitchell_log2_u16_vec(powers)
    return decode_log2_u16_db(codes).reshape(rows, cols)


def save_image(path: str, img_bgr: np.ndarray):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    try:
        import cv2
        if cv2.imwrite(path, img_bgr):
            return
    except ImportError:
        pass
    from PIL import Image
    Image.fromarray(img_bgr[:, :, ::-1]).save(path)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Ultrasonic Acoustic Camera GUI (Tang Nano 20K)")
    ap.add_argument("--sim", action="store_true", help="Run built-in 16-mic Vogel spiral simulator")
    ap.add_argument("--sim-dual", action="store_true", help="Simulate two simultaneous ultrasonic leaks")
    ap.add_argument("--sim-broadband", action="store_true", help="Simulate broadband 25-45 kHz air leak")
    ap.add_argument("--port", type=str, default=None, help="Tang Nano 20K serial port (e.g. COM4 or /dev/ttyUSB1)")
    ap.add_argument("--baud", type=int, default=921600, help="UART baud rate (default: 921600)")
    ap.add_argument("--camera", type=int, default=0, help="OpenCV webcam index (-1 to disable)")
    ap.add_argument("--width", type=int, default=800, help="Display width")
    ap.add_argument("--height", type=int, default=600, help="Display height")
    ap.add_argument("--cam-hfov", type=float, default=62.0, help="Optical camera horizontal FOV (deg)")
    ap.add_argument("--cam-vfov", type=float, default=48.0, help="Optical camera vertical FOV (deg)")
    ap.add_argument("--fov", type=float, default=DEFAULT_FOV_DEG, help="Acoustic grid FOV (deg)")
    ap.add_argument("--dr", type=float, default=10.0, help="Dynamic range window below peak (dB)")
    ap.add_argument("--squelch", type=float, default=30.0, help="Noise-floor squelch threshold (dB)")
    ap.add_argument("--cmap", type=str, default="inferno", choices=COLORMAPS, help="Heatmap colormap")
    ap.add_argument("--sim-theta", type=float, default=None, help="Fixed azimuth angle for --sim")
    ap.add_argument("--sim-phi", type=float, default=None, help="Fixed elevation angle for --sim")
    ap.add_argument("--headless-out", type=str, default=None, help="Render one PNG frame and exit")
    args = ap.parse_args(argv)

    if not args.sim and not args.port:
        args.sim = True

    roi_box = project_acoustic_roi(args.width, args.height, args.cam_hfov, args.cam_vfov, args.fov)

    if args.headless_out:
        th = 10.0 if args.sim_theta is None else args.sim_theta
        ph = -6.0 if args.sim_phi is None else args.sim_phi
        freqs = np.linspace(25_000, 45_000, 9) if args.sim_broadband else [35_000.0]
        sources = [(th, ph, freqs, 0.25)]
        if args.sim_dual:
            sources.append((-12.0, 9.0, [40_000.0], 0.20))
        grid_db = simulate_beamformed_db_grid(sources, fov_deg=args.fov, seed=7)
        bg = make_synthetic_canvas(args.width, args.height)
        out_img, peak = render_acoustic_overlay(
            bg, grid_db, max_alpha=0.80, dynamic_range_db=args.dr, squelch_db=args.squelch,
            cmap_name=args.cmap, roi_box=roi_box, draw_crosshair=True, show_hud=True,
            ac_fov_deg=args.fov, fps=30.0, frame_id=1,
            flags={"cic_comp": True, "swap_lr": False, "bist": False},
            mode_label="SIM-VOGEL16",
        )
        save_image(args.headless_out, out_img)
        est_t, est_p = roi_pixel_to_angles(peak, roi_box, ac_fov_deg=args.fov)
        print(f"Saved {args.headless_out} | peak={peak} ({est_t:+.1f} deg, {est_p:+.1f} deg) | max={grid_db.max():.1f} dB")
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

    cmap_idx = COLORMAPS.index(args.cmap)
    dr_db = args.dr
    squelch_db = args.squelch
    latest_db = np.full((DEFAULT_ROWS, DEFAULT_COLS), -3.0, dtype=np.float64)
    latest_id = 0
    latest_flags = None
    static_bg = make_synthetic_canvas(args.width, args.height)
    composite = static_bg.copy()
    has_drawn = False
    ui_dirty = True
    t0 = time.time()
    t_last = t0
    t_last_frame = None
    fps = 0.0

    try:
        while True:
            if cap is not None:
                ok, cam_frame = cap.read()
                bg = cv2.resize(cam_frame, (args.width, args.height)) if ok else static_bg
            else:
                bg = static_bg

            now = time.time()
            if args.port and ser is not None:
                frames = []
                waiting = ser.in_waiting
                if waiting > 0:
                    frames = parser.feed_bytes(ser.read(waiting))
                    if frames:
                        latest_db = frames[-1]["db"].reshape(DEFAULT_ROWS, DEFAULT_COLS)
                        latest_id = frames[-1]["frame_id"]
                        latest_flags = frames[-1]["flags"]
                        if t_last_frame is not None:
                            dt = max(now - t_last_frame, 1e-4)
                            inst_fps = len(frames) / dt
                            fps = inst_fps if fps == 0.0 else (0.85 * fps + 0.15 * inst_fps)
                        t_last_frame = now
                elif t_last_frame is not None and (now - t_last_frame) > 2.0:
                    fps = 0.0
                    t_last_frame = None
                    ui_dirty = True
                mode_lbl = "LIVE-TN20K"
                need_redraw = (not has_drawn) or bool(frames) or (cap is not None) or ui_dirty
            else:
                elapsed = now - t0
                th = (14.0 * np.sin(elapsed * 0.9)) if args.sim_theta is None else args.sim_theta
                ph = (10.0 * np.cos(elapsed * 0.7)) if args.sim_phi is None else args.sim_phi
                freqs = np.linspace(25_000, 45_000, 9) if args.sim_broadband else [35_000.0]
                srcs = [(th, ph, freqs, 0.25)]
                if args.sim_dual:
                    srcs.append((-th * 0.7, -ph * 0.7, [40_000.0], 0.18))
                latest_db = simulate_beamformed_db_grid(srcs, fov_deg=args.fov, seed=latest_id % 100)
                latest_id += 1
                dt = max(now - t_last, 1e-4)
                t_last = now
                fps = 0.85 * fps + 0.15 * (1.0 / dt)
                mode_lbl = "SIM-VOGEL16"
                need_redraw = True

            if need_redraw:
                composite, _ = render_acoustic_overlay(
                    bg, latest_db, max_alpha=0.80, dynamic_range_db=dr_db, squelch_db=squelch_db,
                    cmap_name=COLORMAPS[cmap_idx], roi_box=roi_box, draw_crosshair=True, show_hud=True,
                    ac_fov_deg=args.fov, fps=fps, frame_id=latest_id, flags=latest_flags,
                    crc_errors=parser.crc_errors, mode_label=mode_lbl,
                )
                cv2.imshow("Ultrasonic Acoustic Camera — Tang Nano 20K", composite)
                has_drawn = True
                ui_dirty = False

            wait_ms = 1 if (need_redraw or cap is not None or not args.port) else 15
            key = cv2.waitKey(wait_ms) & 0xFF
            if key in (27, ord("q"), ord("Q")):
                break
            if key in (ord("c"), ord("C")):
                cmap_idx = (cmap_idx + 1) % len(COLORMAPS)
                ui_dirty = True
            elif key == ord("["):
                dr_db = max(3.0, dr_db - 1.0)
                ui_dirty = True
            elif key == ord("]"):
                dr_db = min(40.0, dr_db + 1.0)
                ui_dirty = True
            elif key in (ord("-"), ord("_")):
                squelch_db = max(0.0, squelch_db - 2.0)
                ui_dirty = True
            elif key in (ord("+"), ord("=")):
                squelch_db = min(90.0, squelch_db + 2.0)
                ui_dirty = True
            elif key in (ord("s"), ord("S")):
                fname = f"acoustic_capture_{int(time.time())}.png"
                save_image(fname, composite)
                print(f"Saved snapshot: {fname}")
            elif ser is not None and key in (ord("b"), ord("B")):
                ser.write(b"b")
            elif ser is not None and key in (ord("l"), ord("L")):
                ser.write(b"s")
            elif ser is not None and key in (ord("r"), ord("R")):
                ser.write(b"r")
    finally:
        if cap is not None:
            cap.release()
        if ser is not None:
            ser.close()
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
