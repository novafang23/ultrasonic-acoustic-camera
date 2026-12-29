"""3-tap symmetric zero-DSP CIC droop compensator ([-11, 86, -11] / 64)."""
import numpy as np


def cic_magnitude(f, N=4, R=8, fs=600_000):
    fs_pdm = fs * R
    f_arr = np.asarray(f, dtype=np.float64)
    f_safe = np.where(f_arr == 0.0, 1e-12, f_arr)
    num = np.sin(np.pi * f_safe * R / fs_pdm)
    den = R * np.sin(np.pi * f_safe / fs_pdm)
    return np.abs((num / den) ** N)


def design_cic_compensator(N=4, R=8, fs=600_000, f_pass=(25_000, 45_000), shift=6):
    """Design a 3-tap symmetric FIR filter [h0, h1, h0] / 2^shift to flatten CIC droop.

    Default shift=6 yields h0=-11, h1=86, h2=-11 (CSD shift-add: 11 = 8 + 2 + 1, zero DSP).
    """
    freqs = np.linspace(f_pass[0], f_pass[1], 100)
    h_cic = cic_magnitude(freqs, N, R, fs)
    target = 1.0 / h_cic
    w = 2.0 * np.pi * freqs / fs
    A = np.column_stack([np.ones_like(w), 2.0 * np.cos(w)])
    (h1, h0), _, _, _ = np.linalg.lstsq(A, target, rcond=None)
    scale = h1 + 2.0 * h0
    h1 /= scale
    h0 /= scale
    q_scale = 1 << shift
    q_h0 = int(round(h0 * q_scale))
    q_h1 = q_scale - 2 * q_h0
    return {"h0": q_h0, "h1": q_h1, "h2": q_h0, "shift": shift}


def apply_compensator(coeffs, N=4, R=8, fs=600_000, f_pass=(25_000, 45_000)):
    """Measure peak-to-peak passband ripple (dB) after CIC droop compensation."""
    freqs = np.linspace(f_pass[0], f_pass[1], 500)
    h_cic = cic_magnitude(freqs, N, R, fs)
    w = 2.0 * np.pi * freqs / fs
    q_scale = 2 ** coeffs["shift"]
    h_comp = (coeffs["h1"] + 2.0 * coeffs["h0"] * np.cos(w)) / q_scale
    total_resp = h_cic * h_comp
    resp_db = 20.0 * np.log10(total_resp / np.max(total_resp))
    return float(np.max(resp_db) - np.min(resp_db))


def cic_compensate_fixed(x, h0=-11, h1=86, shift=6):
    """Bit-exact integer 3-tap CIC droop compensator matching rtl/cic_compensator.v.

    Expects 14-bit signed input samples in [-8192, 8191].
    """
    assert h1 == (1 << shift) - 2 * h0, "Coefficients must satisfy DC gain = 1"
    x1 = 0
    x2 = 0
    half = 1 << (shift - 1)
    k_neg_h0 = -int(h0)
    out = np.empty(len(x), dtype=np.int64)
    for idx, val in enumerate(x):
        x0 = int(val)
        d = (x1 << 1) - x0 - x2
        delta = (k_neg_h0 * d + half) >> shift
        y = x1 + delta
        if y > 8191:
            y = 8191
        elif y < -8192:
            y = -8192
        out[idx] = y
        x2 = x1
        x1 = x0
    return out
