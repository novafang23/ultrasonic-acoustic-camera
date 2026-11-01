import numpy as np

SPEED_OF_SOUND = 343.0  # m/s
FS = 600_000            # 600 kHz PCM
RADIUS = 0.035          # 35 mm array radius

def get_mic_positions(num_mics=16, radius=RADIUS):
    angles = np.linspace(0, 2 * np.pi, num_mics, endpoint=False)
    x = radius * np.cos(angles)
    y = radius * np.sin(angles)
    z = np.zeros_like(x)
    return np.column_stack([x, y, z])

def compute_delays(mic_pos, theta_deg, phi_deg, fs=FS):
    theta = np.radians(theta_deg)
    phi = np.radians(phi_deg)
    # Unit vector toward source
    u = np.array([np.sin(theta) * np.cos(phi), np.sin(phi), np.cos(theta) * np.cos(phi)])
    # Time delay in seconds (relative to center)
    delays_sec = (mic_pos @ u) / SPEED_OF_SOUND
    # Convert to integer sample shifts (center-referenced)
    delays_samples = np.round(delays_sec * fs).astype(int)
    # Normalize to positive delays
    delays_samples -= np.min(delays_samples)
    return delays_samples

def delay_and_sum(pcm_16ch, delays):
    """
    pcm_16ch: (16, num_samples)
    delays: (16,) integer delays
    returns: beamformed audio signal (num_samples,)
    """
    max_d = np.max(delays)
    n_samples = pcm_16ch.shape[1] - max_d
    if n_samples <= 0:
        return np.zeros(0)
    steered = np.zeros(n_samples)
    for m in range(len(delays)):
        d = delays[m]
        steered += pcm_16ch[m, d : d + n_samples]
    return steered
