import numpy as np

def cic_magnitude(f, N=4, R=8, fs=600_000):
    fs_pdm = fs * R
    # Avoid div by 0 at f=0
    f_safe = np.where(f == 0, 1e-12, f)
    num = np.sin(np.pi * f_safe * R / fs_pdm)
    den = R * np.sin(np.pi * f_safe / fs_pdm)
    h = (num / den) ** N
    return np.abs(h)

def design_cic_compensator(N=4, R=8, fs=600_000, f_pass=(25_000, 45_000)):
    """Designs a 3-tap symmetric FIR filter [h0, h1, h0] to flatten CIC droop."""
    freqs = np.linspace(f_pass[0], f_pass[1], 100)
    h_cic = cic_magnitude(freqs, N, R, fs)
    target = 1.0 / h_cic
    # H_fir(w) = h1 + 2*h0*cos(w) = [1, 2*cos(w)] @ [h1, h0]^T
    w = 2 * np.pi * freqs / fs
    A = np.column_stack([np.ones_like(w), 2 * np.cos(w)])
    # Least squares solution
    (h1, h0), _, _, _ = np.linalg.lstsq(A, target, rcond=None)
    # Scale so DC gain is ~ 1.0
    scale = h1 + 2 * h0
    h1 /= scale
    h0 /= scale
    # Quantize to 16-bit integer (Q14)
    q_scale = 16384
    q_h0 = int(round(h0 * q_scale))
    q_h1 = q_scale - 2 * q_h0
    return {"h0": q_h0, "h1": q_h1, "h2": q_h0, "shift": 14}

def apply_compensator(coeffs, N=4, R=8, fs=600_000, f_pass=(25_000, 45_000)):
    """Measures peak-to-peak ripple in dB across the passband after compensation."""
    freqs = np.linspace(f_pass[0], f_pass[1], 500)
    h_cic = cic_magnitude(freqs, N, R, fs)
    w = 2 * np.pi * freqs / fs
    q_scale = 2 ** coeffs["shift"]
    h_comp = (coeffs["h1"] + 2 * coeffs["h0"] * np.cos(w)) / q_scale
    total_resp = h_cic * h_comp
    resp_db = 20 * np.log10(total_resp / np.max(total_resp))
    ripple = np.max(resp_db) - np.min(resp_db)
    return float(ripple)
