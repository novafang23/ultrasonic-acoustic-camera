#!/usr/bin/env python3
"""
Acoustic Camera GUI & Video Overlay Pipeline.
Blends 8x8 ultrasonic beamformed sound energy onto optical video frames.
"""
import numpy as np

def interpolate_acoustic_grid(grid_8x8: np.ndarray, target_shape=(480, 640)) -> np.ndarray:
    """
    Interpolates an 8x8 acoustic energy grid to the video resolution (H, W).
    Uses bilinear interpolation purely in NumPy so OpenCV is optional.
    """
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

def render_acoustic_overlay(optical_frame_bgr: np.ndarray, grid_8x8: np.ndarray, alpha=0.5):
    """
    Blends an 8x8 acoustic heatmap onto an optical BGR video frame.
    Returns: (composite_image, peak_coords)
    """
    h, w = optical_frame_bgr.shape[:2]
    interp_energy = interpolate_acoustic_grid(grid_8x8, (h, w))
    
    # Normalize energy to 0..255
    min_e, max_e = np.min(interp_energy), np.max(interp_energy)
    if max_e > min_e:
        norm_e = ((interp_energy - min_e) / (max_e - min_e) * 255).astype(np.uint8)
    else:
        norm_e = np.zeros((h, w), dtype=np.uint8)

    # Simple JET-like colormap generation in RGB/BGR
    heatmap_bgr = np.zeros((h, w, 3), dtype=np.uint8)
    # Blue: low, Green: mid, Red: high
    heatmap_bgr[:, :, 0] = np.clip(255 - 2 * norm_e, 0, 255)  # Blue
    heatmap_bgr[:, :, 1] = np.clip(255 - 2 * np.abs(norm_e.astype(int) - 128), 0, 255)  # Green
    heatmap_bgr[:, :, 2] = np.clip(2 * norm_e - 255, 0, 255)  # Red

    # Alpha blending
    composite = (optical_frame_bgr * (1.0 - alpha) + heatmap_bgr * alpha).astype(np.uint8)

    # Find peak location
    peak_y, peak_x = np.unravel_index(np.argmax(interp_energy), interp_energy.shape)
    
    return composite, (int(peak_x), int(peak_y))
