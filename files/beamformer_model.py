import numpy as np

SPEED_OF_SOUND = 343.0  # m/s
FS = 600_000            # 600 kHz PCM
RADIUS = 0.035          # 35 mm array radius
# For R=35 mm @ 35 kHz (lambda=9.8 mm), mainlobe-over-sidelobe on an 8x8 grid requires FOV < 42.8 deg.
DEFAULT_FOV_DEG = 40.0


def get_mic_positions(num_mics=16, radius=RADIUS):
    angles = np.linspace(0, 2 * np.pi, num_mics, endpoint=False)
    x = radius * np.cos(angles)
    y = radius * np.sin(angles)
    z = np.zeros_like(x)
    return np.column_stack([x, y, z])


def compute_delays(mic_pos, theta_deg, phi_deg, fs=FS):
    """Causal positive steering delays D_m >= 0 so y[k] = sum_m x_m[k - D_m] aligns arrival from (theta, phi)."""
    theta = np.radians(theta_deg)
    phi = np.radians(phi_deg)
    # Unit vector toward source
    u = np.array([np.sin(theta) * np.cos(phi), np.sin(phi), np.cos(theta) * np.cos(phi)])
    # Advance in seconds relative to origin (closest mic to source has largest advance -> largest D_m)
    delays_sec = (mic_pos @ u) / SPEED_OF_SOUND
    delays_samples = np.round(delays_sec * fs).astype(int)
    delays_samples -= np.min(delays_samples)
    return delays_samples


def simulate_array_wavefront(mic_pos, theta_deg, phi_deg, source_signal, fs=FS):
    """Simulates physical wavefront arrival across mic_pos from (theta_deg, phi_deg).

    Earliest mic receives source_signal at lag 0; farthest mic lags by max(D) - D_m samples.
    """
    steering_delays = compute_delays(mic_pos, theta_deg, phi_deg, fs=fs)
    arrival_lags = int(np.max(steering_delays)) - steering_delays
    n_mics = len(mic_pos)
    n_samples = len(source_signal)
    out = np.zeros((n_mics, n_samples), dtype=source_signal.dtype)
    for m in range(n_mics):
        lag = int(arrival_lags[m])
        if lag < n_samples:
            out[m, lag:] = source_signal[: n_samples - lag]
    return out


def delay_and_sum(pcm_16ch, delays):
    """Causal Delay-and-Sum matching hardware: y[k] = sum_m x_m[k - delays[m]]."""
    max_d = int(np.max(delays))
    n_samples = pcm_16ch.shape[1] - max_d
    if n_samples <= 0:
        return np.zeros(0)
    steered = np.zeros(n_samples, dtype=np.float64)
    for m, d in enumerate(delays):
        start = max_d - int(d)
        steered += pcm_16ch[m, start : start + n_samples]
    return steered


def grid_angles(rows=8, cols=8, fov_deg=DEFAULT_FOV_DEG):
    """Returns (theta_grid, phi_grid) matching top-left to bottom-right image coordinates."""
    phi_grid = np.linspace(fov_deg / 2.0, -fov_deg / 2.0, rows)
    theta_grid = np.linspace(-fov_deg / 2.0, fov_deg / 2.0, cols)
    return theta_grid, phi_grid


def compute_grid_delay_table(mic_pos, rows=8, cols=8, fov_deg=DEFAULT_FOV_DEG, fs=FS):
    """Returns (rows*cols, num_mics) integer steering delays for pixel idx = r * cols + c."""
    theta_grid, phi_grid = grid_angles(rows=rows, cols=cols, fov_deg=fov_deg)
    table = np.zeros((rows * cols, len(mic_pos)), dtype=int)
    for r, phi in enumerate(phi_grid):
        for c, theta in enumerate(theta_grid):
            table[r * cols + c] = compute_delays(mic_pos, theta, phi, fs=fs)
    return table
