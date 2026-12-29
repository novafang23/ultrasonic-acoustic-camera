#!/usr/bin/env python3
"""
PDM -> CIC -> CIC droop compensator -> biquad-bandpass model for the ultrasonic
acoustic-camera front end (16x Knowles SPH0641LU4H-1 @ 4.8 MHz PDM -> 600 kHz PCM).

RTL convention: CIC input = 2*bit - 1 (bit 1 -> +1, bit 0 -> -1).
Usage: python dsp/pdm_chain_sim.py [--ms 20] [--out ./dsp/out] [--bits captured_pm1.npy]
"""
import argparse
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import signal

FS_PDM = 4_800_000
R = 8
FS = FS_PDM // R              # 600 kHz after CIC decimation
F_TARGET = 35_000
BAND = (25_000, 45_000)
COEF_FRAC = 14                # Q3.14 coefficients (18-bit signed)
GUARD = 4                     # Extra fractional LSBs inside biquad cascade
ACC_BITS = 18                 # State / saturation width
CIC_OUT_FULLSCALE_BITS = 12   # Normalized to +/-4096 for every CIC order N

# Default synthetic test stimulus: (frequency Hz, amplitude FS)
TONES = [(3_000, 0.30), (15_000, 0.20), (F_TARGET, 0.15)]
PAL = ["#2B6CB0", "#DD6B20", "#2F855A", "#C53030", "#6B46C1"]


def make_input(n, tones, sigma=0.02, seed=1):
    rng = np.random.default_rng(seed)
    t = np.arange(n) / FS_PDM
    x = sum(a * np.sin(2.0 * np.pi * f * t) for f, a in tones)
    return x + rng.normal(0.0, sigma, n)


def sigma_delta_2nd(x):
    """2nd-order 1-bit sigma-delta modulator model. Returns (+/-1 array, peak integrator)."""
    i1 = 0.0
    i2 = 0.0
    y = 1.0
    out = np.empty(len(x), dtype=np.int64)
    peak = 0.0
    for k, v in enumerate(x):
        i1 += v - y
        i2 += i1 - y
        y = 1.0 if i2 >= 0.0 else -1.0
        out[k] = int(y)
        peak = max(peak, abs(i1), abs(i2))
    return out, peak


def cic_decimate(bits_pm1, N=4, r=R):
    """Bit-exact Hogenauer CIC decimator with wrap-around modular arithmetic."""
    x = bits_pm1.astype(np.int64)
    for _ in range(N):
        x = np.cumsum(x)
    x = x[::r]
    for _ in range(N):
        x = np.diff(x, prepend=0)
    assert np.max(np.abs(x)) <= r ** N, "CIC output exceeds R^N: wrap error"
    shift = int(round(np.log2(r) * N)) - CIC_OUT_FULLSCALE_BITS
    if shift > 0:
        x = (x + (1 << (shift - 1))) >> shift
    elif shift < 0:
        x = x << (-shift)
    return x


def design(kind):
    """Return float second-order sections for the 25-45 kHz bandpass at fs = 600 kHz."""
    k, n = kind
    if k == "butter":
        return signal.butter(n, BAND, "bandpass", fs=FS, output="sos")
    if k == "cheby1":
        return signal.cheby1(n, 1.0, BAND, "bandpass", fs=FS, output="sos")
    raise ValueError(f"Unknown filter kind: {kind}")


def quantize_sos(sos):
    q = np.round(sos * (2 ** COEF_FRAC)).astype(np.int64)
    assert np.all(np.abs(q) < (2 ** 17)), "Coefficient outside 18-bit signed range"
    return q


def pole_radius(qsos):
    worst = 0.0
    for _, _, _, _, a1, a2 in qsos / (2 ** COEF_FRAC):
        worst = max(worst, float(np.max(np.abs(np.roots([1.0, a1, a2])))))
    return worst


def biquad_fixed(x, qsos):
    """Bit-exact integer DF-I biquad cascade matching rtl/pdm_chain_frontend.v."""
    hi, lo = (2 ** (ACC_BITS - 1)) - 1, -(2 ** (ACC_BITS - 1))
    cur = [int(v) << GUARD for v in x]
    sats = 0
    for b0, b1, b2, a0, a1, a2 in (tuple(int(c) for c in s) for s in qsos):
        assert a0 == (1 << COEF_FRAC)
        out = []
        x1 = x2 = y1 = y2 = 0
        for xn in cur:
            acc = b0 * xn + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2
            yn = (acc + (1 << (COEF_FRAC - 1))) >> COEF_FRAC
            if yn > hi or yn < lo:
                sats += 1
                yn = max(lo, min(hi, yn))
            out.append(yn)
            x2, x1 = x1, xn
            y2, y1 = y1, yn
        cur = out
    return np.array(cur, dtype=np.int64), sats


def _psd(y, skip=400):
    f, p = signal.welch(y[skip:].astype(float), FS, window="hann", nperseg=2048)
    return f, p, f[1] - f[0]


def tone_power(f, p, df, f0):
    m = np.abs(f - f0) <= 1000
    near = (np.abs(f - f0) > 2000) & (np.abs(f - f0) < 8000)
    floor = float(np.median(p[near]))
    return max(float(p[m].sum() * df - floor * m.sum() * df), 1e-30), floor


def inband_snr_db(y):
    f, p, df = _psd(y)
    ps, _ = tone_power(f, p, df, F_TARGET)
    nm = (f >= BAND[0]) & (f <= BAND[1]) & (np.abs(f - F_TARGET) > 2500)
    pn = float(p[nm].mean() * (BAND[1] - BAND[0]))
    return 10.0 * np.log10(ps / pn)


def rejection_db(y, tones):
    f, p, df = _psd(y)
    amp = dict(tones)
    p35, _ = tone_power(f, p, df, F_TARGET)
    res = {}
    for f0, a in tones:
        if f0 == F_TARGET:
            continue
        pf, _ = tone_power(f, p, df, f0)
        res[f0] = 10.0 * np.log10((p35 / amp[F_TARGET] ** 2) / (pf / a ** 2))
    return res


def analytic_response(sos_float, freqs):
    _, h = signal.sosfreqz(sos_float, worN=freqs, fs=FS)
    return 20.0 * np.log10(np.abs(h) + 1e-30)


def main():
    default_out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
    ap = argparse.ArgumentParser(description="Ultrasonic PDM -> CIC -> Biquad reference simulation")
    ap.add_argument("--ms", type=float, default=20.0, help="Simulated duration in ms")
    ap.add_argument("--out", default=default_out, help="Output directory for vectors/plots")
    ap.add_argument("--bits", default=None, help="Optional .npy of captured PDM bits as +/-1")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    if a.bits:
        bits = np.load(a.bits).astype(np.int64)
        print(f"Loaded {len(bits)} captured PDM bits.")
    else:
        n = int(a.ms * 1e-3 * FS_PDM)
        bits, peak = sigma_delta_2nd(make_input(n, TONES))
        print(f"Modulator: {n} bits, peak integrator = {peak:.2f}")

    base = ("butter", 2)
    qbase = quantize_sos(design(base))
    print(f"\nBaseline filter {base}: max pole radius after Q3.14 = {pole_radius(qbase):.5f}")
    print("\n[1] CIC order sweep (fixed-point biquads, 2 sections)")
    print(" N | CIC bits | 35k SNR (dB) | 3k rej (dB) | 15k rej (dB) | sat")
    results = {}
    for N in (1, 2, 3, 4, 5):
        c = cic_decimate(bits, N)
        y, sats = biquad_fixed(c, qbase)
        rj = rejection_db(y, TONES)
        results[N] = (c, y)
        print(
            f" {N} |   {1 + 3 * N:2d}     |    {inband_snr_db(y):6.1f}    |"
            f"   {rj[3000]:6.1f}    |    {rj[15000]:6.1f}    | {sats}"
        )

    c4, y4 = results[4]
    y4f = signal.sosfilt(design(base), c4.astype(float))
    err = y4[400:] / (2 ** GUARD) - y4f[400:]
    print(
        f"\n[2] Fixed vs float biquad (N=4): rms error = {np.sqrt(np.mean(err**2)):.3f} LSB, "
        f"signal rms = {np.sqrt(np.mean(y4f[400:]**2)):.1f} LSB"
    )

    gdir = os.path.join(a.out, "golden")
    os.makedirs(gdir, exist_ok=True)
    with open(os.path.join(gdir, "pdm_bits.hex"), "w", encoding="utf-8") as fh:
        fh.writelines(f"{1 if b > 0 else 0:x}\n" for b in bits)
    with open(os.path.join(gdir, "cic_n4_out.hex"), "w", encoding="utf-8") as fh:
        fh.writelines(f"{int(v) & 0x3FFF:04x}\n" for v in c4)
    with open(os.path.join(gdir, "biquad_out.hex"), "w", encoding="utf-8") as fh:
        fh.writelines(f"{int(v) & 0x3FFFF:05x}\n" for v in y4)
    with open(os.path.join(gdir, "biquad_coeffs.txt"), "w", encoding="utf-8") as fh:
        fh.write("# Q3.14 ints. Feedback taps are NEGATED sos a1,a2: y += fb1*y[n-1] + fb2*y[n-2]\n")
        for i, (b0, b1, b2, _, a1, a2) in enumerate(qbase):
            fh.write(f"sec{i}: b0={b0} b1={b1} b2={b2} fb1={-a1} fb2={-a2}\n")
    print(f"Golden vectors written to {gdir}")

    # Summary plot
    fig, ax = plt.subplots(2, 2, figsize=(12, 8))
    f0_, p0_ = signal.welch(bits.astype(float), FS_PDM, nperseg=8192)
    ax[0, 0].semilogx(f0_[1:], 10 * np.log10(p0_[1:] + 1e-14), color="gray")
    ax[0, 0].axvline(F_TARGET, color=PAL[3], ls="--", label="35 kHz")
    ax[0, 0].set(title="Raw PDM bitstream (4.8 MHz)", xlabel="Hz", ylabel="PSD dB/Hz")
    ax[0, 0].legend()

    for N, col in zip((2, 3, 4), (PAL[1], PAL[0], PAL[2])):
        f_, p_, _ = _psd(results[N][0])
        ax[0, 1].plot(f_ / 1e3, 10 * np.log10(p_ / p_.max() + 1e-14), color=col, label=f"CIC N={N}")
    ax[0, 1].axvspan(*(b / 1e3 for b in BAND), color=PAL[2], alpha=0.12, label="25-45 kHz")
    ax[0, 1].set(title="After CIC (600 kHz): order comparison", xlabel="kHz", ylabel="PSD (dB)")
    ax[0, 1].legend()

    f_, p_, _ = _psd(y4)
    ax[1, 0].plot(f_ / 1e3, 10 * np.log10(p_ / p_.max() + 1e-14), color=PAL[0])
    for f0, _ in TONES:
        ax[1, 0].axvline(f0 / 1e3, color=PAL[3], ls=":", lw=1)
    ax[1, 0].set(title="After fixed-point biquads (N=4): 3, 15, 35 kHz", xlabel="kHz", ylabel="PSD (dB)", xlim=(0, 100))

    freqs = np.linspace(1e3, 100e3, 800)
    for (v, ls_s), col in zip([(("butter", 2), "-"), (("butter", 3), "--"), (("butter", 4), "-."), (("cheby1", 3), ":")], PAL):
        qf = quantize_sos(design(v)) / (2 ** COEF_FRAC)
        resp = analytic_response(qf, freqs)
        ref = analytic_response(qf, np.array([F_TARGET]))[0]
        ax[1, 1].plot(freqs / 1e3, resp - ref, ls=ls_s, color=col, label=f"{v[0]} n={v[1]} ({len(qf)} sec)")
    ax[1, 1].axvspan(*(b / 1e3 for b in BAND), color=PAL[2], alpha=0.12)
    ax[1, 1].set(title="Bandpass magnitude (Q3.14 coeffs)", xlabel="kHz", ylabel="dB", ylim=(-80, 5))
    ax[1, 1].legend(fontsize=8)

    for axx in ax.flat:
        axx.spines["top"].set_visible(False)
        axx.spines["right"].set_visible(False)
        axx.grid(alpha=0.3)
    plt.tight_layout()
    png = os.path.join(a.out, "pdm_chain_sim.png")
    plt.savefig(png, dpi=140)
    plt.close(fig)
    print(f"Plot saved: {png}")


if __name__ == "__main__":
    main()
