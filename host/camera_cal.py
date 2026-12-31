"""Optical camera FOV to acoustic grid projection helpers."""
import math


def project_acoustic_roi(
    frame_w: int,
    frame_h: int,
    cam_hfov_deg: float = 62.0,
    cam_vfov_deg: float = 48.0,
    ac_fov_deg: float = 40.0,
):
    """Project the square acoustic FOV (ac_fov_deg x ac_fov_deg) onto the optical frame.

    Uses pinhole tangent projection so a 40 deg acoustic map aligns physically inside a
    wider webcam frame (e.g., 62 deg x 48 deg) rather than stretching edge-to-edge.
    Returns integer pixel box (x0, y0, x1, y1) with x1 > x0, y1 > y0.
    """
    half_ac = math.tan(math.radians(ac_fov_deg * 0.5))
    half_h = math.tan(math.radians(cam_hfov_deg * 0.5))
    half_v = math.tan(math.radians(cam_vfov_deg * 0.5))

    frac_w = min(1.0, half_ac / max(half_h, 1e-6))
    frac_h = min(1.0, half_ac / max(half_v, 1e-6))

    roi_w = max(16, int(round(frame_w * frac_w)))
    roi_h = max(16, int(round(frame_h * frac_h)))
    x0 = (frame_w - roi_w) // 2
    y0 = (frame_h - roi_h) // 2
    return (x0, y0, x0 + roi_w, y0 + roi_h)


def roi_pixel_to_angles(peak_xy, roi_box, ac_fov_deg: float = 40.0):
    """Convert full-frame peak pixel (px, py) inside roi_box back to (theta_deg, phi_deg).

    Intentionally uses linear interpolation to match the uniform-angle beamformer grid
    (`beamformer_model.grid_angles`) resized linearly onto `roi_box` (at 40 deg FOV the
    difference vs pinhole `atan` projection is <= 0.32 deg across the entire ROI).
    """
    px, py = peak_xy
    x0, y0, x1, y1 = roi_box
    w = max(x1 - x0 - 1, 1)
    h = max(y1 - y0 - 1, 1)
    theta = ((px - x0) / w - 0.5) * ac_fov_deg
    phi = (0.5 - (py - y0) / h) * ac_fov_deg
    return float(theta), float(phi)
