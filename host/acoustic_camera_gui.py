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
import threading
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
DEFAULT_SQUELCH_DB = 30.0
_SIM_GRID_CACHE = {}
_CATMULL_ROM_CACHE = {}


def _get_cached_sim_geometry(rows: int, cols: int, fov_deg: float):
    """Cache (mics, delay_table) per (rows, cols, fov_deg) so --sim avoids per-frame recomputation."""
    key = (int(rows), int(cols), round(float(fov_deg), 6))
    cached = _SIM_GRID_CACHE.get(key)
    if cached is None:
        mics = get_mic_positions(16)
        delay_table = compute_grid_delay_table(mics, rows=rows, cols=cols, fov_deg=fov_deg, fs=FS)
        cached = (mics, delay_table)
        _SIM_GRID_CACHE[key] = cached
    return cached


def _serial_exception_types():
    try:
        import serial
        return (serial.SerialException, OSError)
    except ImportError:
        return (OSError,)


def poll_serial_frames(ser, parser: AcousticFrameParser):
    """Read pending serial bytes without crashing on USB unplug.

    Returns (frames, ok). When ok is False, the caller should treat the port as disconnected.
    """
    try:
        waiting = ser.in_waiting
        if waiting > 0:
            return parser.feed_bytes(ser.read(waiting)), True
        return [], True
    except _serial_exception_types():
        return [], False


def send_serial_command(ser, payload: bytes) -> bool:
    """Send a live control byte to the FPGA, returning False if the serial link dropped."""
    try:
        ser.write(payload)
        return True
    except _serial_exception_types():
        return False


class SerialFrameReader:
    """Dedicated background serial reader thread preventing Windows 4 KB RX buffer overflows.

    Continuously drains UART bytes into AcousticFrameParser decoupled from webcam capture
    and GUI rendering, retaining only the latest complete CRC-verified frame.
    """

    def __init__(self, port: str, baud: int = 921600, timeout: float = 0.02, port_factory=None):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self._port_factory = port_factory
        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._reconnect_evt = threading.Event()
        self._ser = None
        self._parser = AcousticFrameParser()
        self._latest_frame = None
        self._frame_seq = 0
        self._fps = 0.0
        self._last_frame_time = None
        self._disconnected = False
        self._thread = None

    def _open_port(self):
        if self._port_factory is not None:
            ser = self._port_factory(self.port, self.baud, self.timeout)
        else:
            import serial
            ser = serial.Serial(self.port, self.baud, timeout=self.timeout)
        if hasattr(ser, "set_buffer_size"):
            try:
                ser.set_buffer_size(rx_size=65536, tx_size=4096)
            except _serial_exception_types():
                pass
        return ser

    def _close_port(self):
        ser = self._ser
        self._ser = None
        if ser is not None:
            try:
                ser.close()
            except _serial_exception_types():
                pass

    def start(self):
        if self._thread is not None:
            return
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._run, name="AcousticSerialReader", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_evt.set()
        self._reconnect_evt.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        with self._lock:
            self._close_port()

    def request_reconnect(self):
        self._reconnect_evt.set()

    def send_command(self, payload: bytes) -> bool:
        with self._lock:
            if self._ser is None:
                return False
            if send_serial_command(self._ser, payload):
                return True
            self._close_port()
            self._disconnected = True
            self._fps = 0.0
            self._last_frame_time = None
            return False

    def get_snapshot(self):
        """Return (latest_frame, seq, fps, crc_errors, disconnected) without blocking."""
        with self._lock:
            now = time.time()
            if self._last_frame_time is not None and (now - self._last_frame_time) > 2.0:
                self._fps = 0.0
                self._last_frame_time = None
            return (
                self._latest_frame,
                self._frame_seq,
                self._fps,
                self._parser.crc_errors,
                self._disconnected,
            )

    def _run(self):
        last_open_try = 0.0
        while not self._stop_evt.is_set():
            with self._lock:
                ser = self._ser
            if ser is None:
                now = time.time()
                if self._reconnect_evt.is_set() or (now - last_open_try) >= 2.0 or last_open_try == 0.0:
                    self._reconnect_evt.clear()
                    last_open_try = now
                    try:
                        opened = self._open_port()
                        with self._lock:
                            self._ser = opened
                            self._parser.buf.clear()
                            self._disconnected = False
                    except _serial_exception_types():
                        with self._lock:
                            self._disconnected = True
                else:
                    self._reconnect_evt.wait(timeout=0.05)
                continue

            try:
                waiting = ser.in_waiting
                chunk = ser.read(waiting if waiting > 0 else 256)
            except _serial_exception_types():
                with self._lock:
                    self._close_port()
                    self._disconnected = True
                    self._fps = 0.0
                    self._last_frame_time = None
                continue

            if not chunk:
                continue

            with self._lock:
                frames = self._parser.feed_bytes(chunk)
                if frames:
                    now = time.time()
                    self._latest_frame = frames[-1]
                    self._frame_seq += len(frames)
                    if self._last_frame_time is not None:
                        dt = max(now - self._last_frame_time, 1e-4)
                        inst_fps = len(frames) / dt
                        self._fps = inst_fps if self._fps == 0.0 else (0.85 * self._fps + 0.15 * inst_fps)
                    self._last_frame_time = now


def fit_camera_frame(frame_bgr: np.ndarray, target_w: int, target_h: int) -> np.ndarray:
    """Center-crop webcam frame to target aspect ratio before resizing so FOV isn't stretched."""
    src_h, src_w = frame_bgr.shape[:2]
    if src_h <= 0 or src_w <= 0:
        return frame_bgr
    target_ar = float(target_w) / max(float(target_h), 1.0)
    src_ar = float(src_w) / max(float(src_h), 1.0)
    cropped = frame_bgr
    if abs(src_ar - target_ar) > 1e-3:
        if src_ar > target_ar:
            # Wider camera (e.g., 16:9 into 4:3): crop left/right symmetrically
            crop_w = max(1, int(round(src_h * target_ar)))
            x0 = (src_w - crop_w) // 2
            cropped = frame_bgr[:, x0 : x0 + crop_w]
        else:
            crop_h = max(1, int(round(src_w / target_ar)))
            y0 = (src_h - crop_h) // 2
            cropped = frame_bgr[y0 : y0 + crop_h, :]
    if cropped.shape[1] == target_w and cropped.shape[0] == target_h:
        return cropped
    try:
        import cv2
        return cv2.resize(cropped, (target_w, target_h), interpolation=cv2.INTER_AREA)
    except ImportError:
        ys = np.linspace(0, cropped.shape[0] - 1, target_h).round().astype(int)
        xs = np.linspace(0, cropped.shape[1] - 1, target_w).round().astype(int)
        return cropped[np.ix_(ys, xs)]


def _catmull_rom_weights(n_in: int, n_out: int) -> np.ndarray:
    """Build cached corner-aligned (align_corners=True) 1D Catmull-Rom weight matrix (n_out, n_in).

    Maps grid index 0 -> pixel 0 and index (n_in - 1) -> pixel (n_out - 1), matching
    project_acoustic_roi() and roi_pixel_to_angles() exactly with zero half-cell shrink.
    """
    key = (int(n_in), int(n_out))
    cached = _CATMULL_ROM_CACHE.get(key)
    if cached is not None:
        return cached
    if n_in <= 1:
        w = np.ones((max(1, n_out), max(1, n_in)), dtype=np.float64)
        _CATMULL_ROM_CACHE[key] = w
        return w
    t = np.linspace(0.0, n_in - 1, n_out, dtype=np.float64)
    i1 = np.clip(np.floor(t).astype(int), 0, n_in - 1)
    u = t - i1
    i0 = np.clip(i1 - 1, 0, n_in - 1)
    i2 = np.clip(i1 + 1, 0, n_in - 1)
    i3 = np.clip(i1 + 2, 0, n_in - 1)
    u2 = u * u
    u3 = u2 * u
    w0 = 0.5 * (-u + 2.0 * u2 - u3)
    w1 = 0.5 * (2.0 - 5.0 * u2 + 3.0 * u3)
    w2 = 0.5 * (u + 4.0 * u2 - 3.0 * u3)
    w3 = 0.5 * (-u2 + u3)
    W = np.zeros((n_out, n_in), dtype=np.float64)
    rows = np.arange(n_out)
    np.add.at(W, (rows, i0), w0)
    np.add.at(W, (rows, i1), w1)
    np.add.at(W, (rows, i2), w2)
    np.add.at(W, (rows, i3), w3)
    _CATMULL_ROM_CACHE[key] = W
    return W


def _catmull_rom_1d(arr, new_len, axis):
    """Corner-aligned 1D cubic Catmull-Rom interpolation along the specified axis."""
    arr = np.asarray(arr, dtype=np.float64)
    if axis == 1:
        return arr @ _catmull_rom_weights(arr.shape[1], new_len).T
    return _catmull_rom_weights(arr.shape[0], new_len) @ arr


def interpolate_acoustic_grid(grid_2d: np.ndarray, target_shape=(480, 640)) -> np.ndarray:
    """Corner-aligned bicubic Catmull-Rom upsampling of an 11x11 (or arbitrary 2D) grid to (H, W).

    Uses align_corners=True (grid indices 0..N-1 map exactly onto ROI edges 0..W-1/H-1)
    rather than cv2.resize's align_corners=False convention, preventing the 10/11 radial
    heatmap compression and a=-0.75 bicubic overshoot shift between heatmap and crosshair.
    """
    grid = np.asarray(grid_2d, dtype=np.float64)
    if grid.ndim == 1:
        side = int(round(np.sqrt(grid.size)))
        grid = grid.reshape(side, side)
    h, w = int(target_shape[0]), int(target_shape[1])
    wy = _catmull_rom_weights(grid.shape[0], h)
    wx = _catmull_rom_weights(grid.shape[1], w)
    return (wy @ grid) @ wx.T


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
    except ImportError:
        return _apply_colormap_matplotlib_bgr(norm_u8, cmap_name=cmap_name)


def _apply_colormap_matplotlib_bgr(norm_u8: np.ndarray, cmap_name: str = "inferno") -> np.ndarray:
    """Matplotlib colormap fallback using matplotlib.colormaps (compatible with matplotlib 3.7+)."""
    import matplotlib
    name = cmap_name if cmap_name in COLORMAPS else "inferno"
    mpl_cmap = matplotlib.colormaps[name]
    rgba = mpl_cmap(norm_u8.astype(np.float64) / 255.0)
    rgb_u8 = np.clip(rgba[:, :, :3] * 255.0, 0, 255).astype(np.uint8)
    return rgb_u8[:, :, ::-1].copy()


def estimate_subpixel_peak(grid_2d: np.ndarray, roi_box, interp_db: np.ndarray = None):
    """Locate the exact peak pixel (px, py) on the corner-aligned interpolated acoustic surface.

    Using the same corner-aligned Catmull-Rom surface rendered as the thermal heatmap keeps
    the crosshair locked dead-center on the brightest hotspot across the full FOV (including
    edges and corners, where 1D interior-only parabolic fits previously snapped to the border).
    """
    x0, y0, x1, y1 = roi_box
    roi_h, roi_w = max(1, y1 - y0), max(1, x1 - x0)
    if interp_db is None:
        interp_db = interpolate_acoustic_grid(grid_2d, (roi_h, roi_w))
    pr, pc = np.unravel_index(np.argmax(interp_db), interp_db.shape)

    dr = 0.0
    if 0 < pr < roi_h - 1:
        y0v, y1v, y2v = interp_db[pr - 1, pc], interp_db[pr, pc], interp_db[pr + 1, pc]
        denom = y0v - 2.0 * y1v + y2v
        if abs(denom) > 1e-12:
            dr = float(np.clip(0.5 * (y0v - y2v) / denom, -0.5, 0.5))

    dc = 0.0
    if 0 < pc < roi_w - 1:
        x0v, x1v, x2v = interp_db[pr, pc - 1], interp_db[pr, pc], interp_db[pr, pc + 1]
        denom = x0v - 2.0 * x1v + x2v
        if abs(denom) > 1e-12:
            dc = float(np.clip(0.5 * (x0v - x2v) / denom, -0.5, 0.5))

    px = float(x0 + pc + dc)
    py = float(y0 + pr + dr)
    return (int(round(px)), int(round(py))), px, py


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
    live_serial: bool = False,
    status_banner: str = None,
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

        # Optional warning banner (e.g., USB serial disconnect)
        if status_banner:
            cv2.rectangle(img, (12, 42), (w - 12, 70), (24, 34, 185), -1)
            cv2.putText(img, status_banner, (22, 61),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.50, (255, 255, 255), 1, cv2.LINE_AA)

        # Bottom status bar
        flg_str = ""
        if flags:
            flg_str = f"COMP:{int(flags.get('cic_comp', 0))} SWAP:{int(flags.get('swap_lr', 0))} BIST:{int(flags.get('bist', 0))} | "
        fpga_hints = "  B:BIST  L:Swap  R:Reset" if live_serial else ""
        bot_txt = f"{flg_str}CMAP:{cmap_name.upper()} | CRC:{crc_errors} | Q:Quit S:Save C:Map [/]:DR -/+:Sq{fpga_hints}"
        cv2.putText(img, bot_txt, (12, h - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (225, 213, 203), 1, cv2.LINE_AA)
    except ImportError:
        pass


def render_acoustic_overlay(
    optical_frame_bgr: np.ndarray,
    grid_db: np.ndarray,
    max_alpha: float = 0.78,
    dynamic_range_db: float = 10.0,
    squelch_db: float = DEFAULT_SQUELCH_DB,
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
    live_serial: bool = False,
    status_banner: str = None,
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
    interp_db = interpolate_acoustic_grid(grid, (roi_h, roi_w)) if active else None
    peak_xy, _, _ = estimate_subpixel_peak(grid, roi_box, interp_db=interp_db)

    if active:
        vmax_vis = max(vmax_db, float(np.max(interp_db)))
        t = np.clip((interp_db - vmin_db) / (vmax_vis - vmin_db), 0.0, 1.0)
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
            fps=fps, frame_id=frame_id, flags=flags, crc_errors=crc_errors,
            mode_label=mode_label, live_serial=live_serial, status_banner=status_banner,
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
    mics, delay_table = _get_cached_sim_geometry(rows, cols, fov_deg)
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
    ap.add_argument("--squelch", type=float, default=DEFAULT_SQUELCH_DB, help="Noise-floor squelch threshold (dB)")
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

    reader = None
    if args.port:
        reader = SerialFrameReader(args.port, baud=args.baud, timeout=0.02)
        reader.start()

    cmap_idx = COLORMAPS.index(args.cmap)
    dr_db = args.dr
    squelch_db = args.squelch
    latest_db = np.full((DEFAULT_ROWS, DEFAULT_COLS), -3.0, dtype=np.float64)
    latest_id = 0
    latest_flags = None
    last_seen_seq = 0
    last_seen_disc = None
    crc_errors = 0
    static_bg = make_synthetic_canvas(args.width, args.height)
    composite = static_bg.copy()
    has_drawn = False
    ui_dirty = True
    t0 = time.time()
    t_last = t0
    fps = 0.0

    try:
        while True:
            if cap is not None:
                ok, cam_frame = cap.read()
                bg = fit_camera_frame(cam_frame, args.width, args.height) if ok else static_bg
            else:
                bg = static_bg

            now = time.time()
            status_banner = None
            if reader is not None:
                latest_frame, seq, fps, crc_errors, serial_disconnected = reader.get_snapshot()
                got_new = (seq != last_seen_seq) and (latest_frame is not None)
                if got_new:
                    last_seen_seq = seq
                    latest_db = latest_frame["db"].reshape(DEFAULT_ROWS, DEFAULT_COLS)
                    latest_id = latest_frame["frame_id"]
                    latest_flags = latest_frame["flags"]
                if serial_disconnected != last_seen_disc:
                    last_seen_disc = serial_disconnected
                    ui_dirty = True

                if serial_disconnected:
                    mode_lbl = "DISCONNECTED"
                    status_banner = f"SERIAL DISCONNECTED ({args.port}) - Reconnecting... Press R to retry or Q to quit"
                else:
                    mode_lbl = "LIVE-TN20K"
                need_redraw = (not has_drawn) or got_new or (cap is not None) or ui_dirty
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
                    crc_errors=crc_errors, mode_label=mode_lbl,
                    live_serial=bool(args.port), status_banner=status_banner,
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
            elif reader is not None and key in (ord("b"), ord("B")):
                reader.send_command(b"b")
            elif reader is not None and key in (ord("l"), ord("L")):
                reader.send_command(b"s")
            elif reader is not None and key in (ord("r"), ord("R")):
                if not reader.send_command(b"r"):
                    reader.request_reconnect()
    finally:
        if cap is not None:
            cap.release()
        if reader is not None:
            reader.stop()
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
