"""Acoustic array geometry, Delay-and-Sum beamformer, Mitchell log2 encoder, and ROM generator.

Default geometry: 16-mic Vogel golden-angle spiral (R = 22.0..37.5 mm, phi0 = 310 deg),
matched into 8 nearest-neighbor pairs ordered CCW (MK1..MK16 -> DATA_0..DATA_7) to
match pcb/90mm-ultrasonic-microphone-array.kicad_pcb to < 0.01 mm.
Default FOV grid: odd 11x11 (121 pixels) over 40 deg x 40 deg (exact (0, 0) center at idx 60).
"""
import math
import os
import numpy as np

SPEED_OF_SOUND = 343.0     # m/s @ 20 C
FS = 600_000               # 600 kHz decimated PCM sample rate
DEFAULT_ROWS = 11
DEFAULT_COLS = 11
DEFAULT_NUM_PIXELS = DEFAULT_ROWS * DEFAULT_COLS  # 121
DEFAULT_FOV_DEG = 40.0

# Vogel golden-angle spiral parameters (shared single source of truth with PCB)
SPIRAL_R_MIN_M = 0.0220
SPIRAL_R_MAX_M = 0.0375
SPIRAL_PHASE_DEG = 310.0
LEGACY_UCA_RADIUS_M = 0.035


def get_uca_positions(num_mics=16, radius=LEGACY_UCA_RADIUS_M):
    """Legacy uniform circular array geometry (kept for A/B sidelobe comparison)."""
    angles = np.linspace(0.0, 2.0 * np.pi, num_mics, endpoint=False)
    return np.column_stack([radius * np.cos(angles), radius * np.sin(angles), np.zeros(num_mics)])


def get_vogel_spiral_positions(
    num_mics=16,
    r_min=SPIRAL_R_MIN_M,
    r_max=SPIRAL_R_MAX_M,
    phase_deg=SPIRAL_PHASE_DEG,
):
    """Deterministic 16-mic Vogel golden-angle spiral grouped into 8 close CCW pairs.

    Even indices (0, 2, ..., 14 -> MK1, MK3, ..., MK15) pair with odd indices
    (1, 3, ..., 15 -> MK2, MK4, ..., MK16) on DATA_0..DATA_7.
    """
    assert num_mics % 2 == 0, "num_mics must be even for DDR PDM pairing"
    ga = math.pi * (3.0 - math.sqrt(5.0))
    k = np.arange(num_mics, dtype=np.float64)
    r = np.sqrt(r_min ** 2 + (r_max ** 2 - r_min ** 2) * (k / (num_mics - 1)))
    ang = k * ga + math.radians(phase_deg)
    xy = np.column_stack([r * np.cos(ang), r * np.sin(ang)])

    # Deterministic greedy nearest-neighbor pairing
    edges = sorted(
        (float(np.linalg.norm(xy[i] - xy[j])), i, j)
        for i in range(num_mics)
        for j in range(i + 1, num_mics)
    )
    used = [False] * num_mics
    pairs = []
    for _, i, j in edges:
        if not used[i] and not used[j]:
            used[i] = True
            used[j] = True
            # Place smaller-radius mic first (inner=SELECT GND, outer=SELECT VDD) for clean escapes
            if np.hypot(*xy[i]) <= np.hypot(*xy[j]):
                pairs.append((i, j))
            else:
                pairs.append((j, i))

    # Order pairs CCW starting from +X (0 deg)
    pairs.sort(
        key=lambda pr: math.degrees(
            math.atan2(0.5 * (xy[pr[0], 1] + xy[pr[1], 1]), 0.5 * (xy[pr[0], 0] + xy[pr[1], 0]))
        )
        % 360.0
    )

    ordered = np.zeros((num_mics, 3), dtype=np.float64)
    out_idx = 0
    for i, j in pairs:
        ordered[out_idx, :2] = xy[i]
        ordered[out_idx + 1, :2] = xy[j]
        out_idx += 2
    return ordered


def get_mic_positions(num_mics=16, radius=None):
    """Return canonical microphone coordinates (x, y, z) in meters (Vogel spiral by default)."""
    if radius is not None:
        return get_uca_positions(num_mics=num_mics, radius=radius)
    return get_vogel_spiral_positions(num_mics=num_mics)


def compute_delays(mic_pos, theta_deg, phi_deg, fs=FS):
    """Causal positive integer steering delays D_m >= 0 so y[k] = sum_m x_m[k - D_m] aligns (theta, phi)."""
    theta = np.radians(theta_deg)
    phi = np.radians(phi_deg)
    u = np.array([np.sin(theta) * np.cos(phi), np.sin(phi), np.cos(theta) * np.cos(phi)])
    delays_sec = (mic_pos @ u) / SPEED_OF_SOUND
    delays_samples = np.round(delays_sec * fs).astype(int)
    delays_samples -= int(np.min(delays_samples))
    return delays_samples


def simulate_wavefront_continuous(
    mic_pos,
    theta_deg,
    phi_deg,
    freqs_hz,
    n_samples,
    fs=FS,
    amps=None,
    phases=None,
    noise_std=0.0,
    seed=0,
    range_m=None,
):
    """Generate true continuous-time fractional-delay wavefront across mic_pos.

    Supports plane-wave (range_m=None) or near-field spherical-wave (range_m in meters),
    narrowband single tone or broadband ultrasonic leak spectrum.
    """
    freqs = np.atleast_1d(np.asarray(freqs_hz, dtype=np.float64))
    if amps is None:
        amps = np.full(len(freqs), 1.0 / math.sqrt(len(freqs)), dtype=np.float64)
    else:
        amps = np.atleast_1d(np.asarray(amps, dtype=np.float64))
    if phases is None:
        phases = np.zeros(len(freqs), dtype=np.float64)
    else:
        phases = np.atleast_1d(np.asarray(phases, dtype=np.float64))

    theta = math.radians(theta_deg)
    phi = math.radians(phi_deg)
    u = np.array([math.sin(theta) * math.cos(phi), math.sin(phi), math.cos(theta) * math.cos(phi)])

    if range_m is None:
        adv = (mic_pos @ u) / SPEED_OF_SOUND
        lags = float(np.max(adv)) - adv
    else:
        src = range_m * u
        dists = np.linalg.norm(mic_pos - src[None, :], axis=1)
        lags = (dists - float(np.min(dists))) / SPEED_OF_SOUND

    t = np.arange(n_samples, dtype=np.float64) / fs
    out = np.zeros((len(mic_pos), n_samples), dtype=np.float64)
    for m in range(len(mic_pos)):
        tm = t - lags[m]
        sig = np.zeros(n_samples, dtype=np.float64)
        for f_hz, a, ph in zip(freqs, amps, phases):
            sig += a * np.sin(2.0 * np.pi * f_hz * tm + ph)
        out[m] = sig

    if noise_std > 0.0:
        rng = np.random.default_rng(seed)
        out += rng.normal(0.0, noise_std, size=out.shape)
    return out


def simulate_array_wavefront(mic_pos, theta_deg, phi_deg, source_signal, fs=FS):
    """Integer-shifted wavefront helper (used for bit-exact RTL comparison)."""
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
        return np.zeros(0, dtype=np.float64)
    steered = np.zeros(n_samples, dtype=np.float64)
    for m, d in enumerate(delays):
        start = max_d - int(d)
        steered += pcm_16ch[m, start : start + n_samples]
    return steered


def grid_angles(rows=DEFAULT_ROWS, cols=DEFAULT_COLS, fov_deg=DEFAULT_FOV_DEG):
    """Return (theta_grid, phi_grid) matching top-left to bottom-right image coordinates."""
    phi_grid = np.linspace(fov_deg / 2.0, -fov_deg / 2.0, rows)
    theta_grid = np.linspace(-fov_deg / 2.0, fov_deg / 2.0, cols)
    return theta_grid, phi_grid


def compute_grid_delay_table(mic_pos, rows=DEFAULT_ROWS, cols=DEFAULT_COLS, fov_deg=DEFAULT_FOV_DEG, fs=FS):
    """Return (rows*cols, num_mics) integer steering delays for pixel idx = r * cols + c."""
    theta_grid, phi_grid = grid_angles(rows=rows, cols=cols, fov_deg=fov_deg)
    table = np.zeros((rows * cols, len(mic_pos)), dtype=int)
    for r, phi in enumerate(phi_grid):
        for c, theta in enumerate(theta_grid):
            table[r * cols + c] = compute_delays(mic_pos, theta, phi, fs=fs)
    return table


def mitchell_log2_u16(power_u36):
    """Bit-exact 16-bit Mitchell log2 encoder matching rtl/snapshot_beamformer.v.

    Input: unsigned 36-bit integer mean_power in [0, 2^36 - 1].
    Output: uint16 = 0 if power==0 else ((msb_idx + 1) << 10) | mantissa_10bit.
    Covers >108 dB dynamic range; 0.0042 dB worst-case float-decoded error
    (< 0.27 dB if read linearly as raw Mitchell log2).
    """
    val = int(power_u36)
    if val <= 0:
        return 0
    val = min(val, (1 << 36) - 1)
    k = val.bit_length() - 1  # floor(log2(val)), in 0..35
    if k >= 10:
        mant = (val >> (k - 10)) & 0x3FF
    else:
        mant = (val << (10 - k)) & 0x3FF
    return ((k + 1) << 10) | mant


def mitchell_log2_u16_vec(powers):
    """Vectorized wrapper around mitchell_log2_u16."""
    arr = np.asarray(powers, dtype=np.int64)
    out = np.empty(arr.shape, dtype=np.uint16)
    flat_in = arr.ravel()
    flat_out = out.ravel()
    for i in range(len(flat_in)):
        flat_out[i] = mitchell_log2_u16(int(flat_in[i]))
    return out


def decode_log2_u16_power(code_u16):
    """Decode Mitchell uint16 code back to linear power estimate (relative to LSB=1)."""
    arr = np.asarray(code_u16, dtype=np.uint16)
    exp = (arr >> 10).astype(np.int32)
    mant = (arr & 0x3FF).astype(np.float64)
    power = np.zeros(arr.shape, dtype=np.float64)
    nz = exp > 0
    power[nz] = (1.0 + mant[nz] / 1024.0) * np.exp2(exp[nz] - 1)
    return power


def decode_log2_u16_db(code_u16, floor_db=-3.0):
    """Decode Mitchell uint16 code to relative dB (0 dB = mean_power 1)."""
    p = decode_log2_u16_power(code_u16)
    db = np.full(p.shape, float(floor_db), dtype=np.float64)
    nz = p > 0.0
    db[nz] = 10.0 * np.log10(p[nz])
    return db


def snapshot_beamform_frame(pcm_16ch, delay_table, max_delay=64, integrate_len=128):
    """Bit-exact Python model of rtl/snapshot_beamformer.v (zero rolling shutter).

    Expects pcm_16ch shaped (16, >= max_delay + integrate_len) of 18-bit signed integers.
    Returns (energies_u16[num_pixels], mean_powers_u36[num_pixels]).
    """
    n_pix = delay_table.shape[0]
    energies = np.zeros(n_pix, dtype=np.uint16)
    powers = np.zeros(n_pix, dtype=np.int64)
    shift = int(round(math.log2(integrate_len)))
    assert (1 << shift) == integrate_len, "integrate_len must be a power of 2"

    for p_idx in range(n_pix):
        delays = delay_table[p_idx]
        acc_power = 0
        for s in range(max_delay, max_delay + integrate_len):
            bsum = 0
            for m in range(16):
                bsum += int(pcm_16ch[m, s - int(delays[m])])
            # Arithmetic right shift by 4 -> 18-bit signed (matches beam_sum[21:4])
            bs_18 = bsum >> 4
            if bs_18 > 131071:
                bs_18 = 131071
            elif bs_18 < -131072:
                bs_18 = -131072
            acc_power += bs_18 * bs_18
        mean_p = min(acc_power >> shift, (1 << 36) - 1)
        powers[p_idx] = mean_p
        energies[p_idx] = mitchell_log2_u16(mean_p)
    return energies, powers


def generate_delay_rom(
    out_path,
    rows=DEFAULT_ROWS,
    cols=DEFAULT_COLS,
    fov_deg=DEFAULT_FOV_DEG,
    fs=FS,
):
    """Write packed 112-bit steering delay ROM hex file (121 entries for 11x11 Vogel spiral)."""
    mic_pos = get_vogel_spiral_positions(16)
    table = compute_grid_delay_table(mic_pos, rows=rows, cols=cols, fov_deg=fov_deg, fs=fs)
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    with open(out_path, "w", encoding="utf-8", newline="\n") as f:
        for row in table:
            packed = 0
            for m, d in enumerate(row):
                assert 0 <= int(d) < 64, f"Delay {d} exceeds MAX_DELAY=64"
                packed |= (int(d) & 0x7F) << (m * 7)
            f.write(f"{packed:028x}\n")
    return table


if __name__ == "__main__":
    root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    rom_path = os.path.join(root, "rtl", "delay_rom.hex")
    tbl = generate_delay_rom(rom_path)
    print(f"Wrote {len(tbl)} entries ({DEFAULT_ROWS}x{DEFAULT_COLS}) to {rom_path} (max_delay={tbl.max()})")
