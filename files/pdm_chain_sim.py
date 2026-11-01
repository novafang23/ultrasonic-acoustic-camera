#!/usr/bin/env python3
"""
PDM -> CIC -> biquad-bandpass model for the ultrasonic acoustic-camera front end.

What it does
  1. Simulates a 1-bit PDM mic (2nd-order sigma-delta MODEL; the real SPH0641's
     modulator order is not documented here -> rerun with --bits on real data).
  2. Integer (bit-exact) CIC decimator, N stages, R=8, wrap-around arithmetic.
  3. Integer Direct-Form-I biquad cascade, Q3.14 (18-bit) coefficients, 18-bit state.
  4. Sweeps CIC order and filter type, MEASURES in-band SNR and tone rejection.
  5. Writes golden vectors (hex) for a Verilog $readmemh testbench.

RTL convention: CIC input = 2*bit - 1  (bit 1 -> +1, bit 0 -> -1).
Usage:  python3 pdm_chain_sim.py [--ms 20] [--out ./out] [--bits captured_pm1.npy]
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
FS = FS_PDM // R              # 600 kHz after CIC
F_TARGET = 35_000
BAND = (25_000, 45_000)
COEF_FRAC = 14                # Q3.14 coefficients (18-bit signed: SOS numerators contain exact +/-2.0)
GUARD = 4                     # extra LSBs carried inside the biquads
ACC_BITS = 18                 # state / saturation width
CIC_OUT_FULLSCALE_BITS = 12   # CIC output normalised to +/-4096 for every N

# input tones: (frequency Hz, amplitude)
TONES = [(3_000, 0.30), (15_000, 0.20), (F_TARGET, 0.15)]

PAL = ["#4C72B0", "#DD8452", "#55A868", "#C44E52", "#8172B3"]


# ----------------------------------------------------------------- stimulus
def make_input(n, tones, sigma=0.02, seed=1):
    rng = np.random.default_rng(seed)
    t = np.arange(n) / FS_PDM
    x = sum(a * np.sin(2 * np.pi * f * t) for f, a in tones)
    return x + rng.normal(0, sigma, n)


def sigma_delta_2nd(x):
    """2nd-order 1-bit modulator. Returns (+/-1 int array, peak integrator)."""
    i1 = i2 = 0.0
    y = 1.0
    out = np.empty(len(x), dtype=np.int64)
    peak = 0.0
    for k, v in enumerate(x):
        i1 += v - y
        i2 += i1 - y
        y = 1.0 if i2 >= 0 else -1.0
        out[k] = int(y)
        peak = max(peak, abs(i1), abs(i2))
    return out, peak


# --------------------------------------------------------------------- CIC
def cic_decimate(bits_pm1, N, r=R):
    """Hogenauer CIC with modular arithmetic. int64 wraps like RTL registers;
    the result is exact because the true output fits in 1 + N*log2(R) bits."""
    x = bits_pm1.astype(np.int64)
    for _ in range(N):
        x = np.cumsum(x)               # integrators @ 4.8 MHz (wrap mod 2^64)
    x = x[::r]
    for _ in range(N):
        x = np.diff(x, prepend=0)      # combs @ 600 kHz
    assert np.max(np.abs(x)) <= r ** N, "CIC output exceeds R^N: wrap error"
    # normalise every N to the same +/-4096 full scale (output pruning)
    shift = int(round(np.log2(r) * N)) - CIC_OUT_FULLSCALE_BITS
    if shift > 0:
        x = (x + (1 << (shift - 1))) >> shift
    elif shift < 0:
        x = x << (-shift)
    return x


# ----------------------------------------------------------------- biquads
def design(kind):
    """Return float SOS for the 25-45 kHz band at fs = 600 kHz."""
    k, n = kind
    if k == "butter":
        return signal.butter(n, BAND, "bandpass", fs=FS, output="sos")
    if k == "cheby1":
        return signal.cheby1(n, 1.0, BAND, "bandpass", fs=FS, output="sos")
    raise ValueError(kind)


def quantize_sos(sos):
    q = np.round(sos * 2 ** COEF_FRAC).astype(np.int64)
    assert np.all(np.abs(q) < 2 ** 17), "coefficient outside 18-bit signed range"
    return q


def pole_radius(qsos):
    worst = 0.0
    for b0, b1, b2, a0, a1, a2 in qsos / 2 ** COEF_FRAC:
        worst = max(worst, np.max(np.abs(np.roots([1.0, a1, a2]))))
    return worst


def biquad_fixed(x, qsos):
    """Integer DF-I cascade. y[n] = (b0x0 + b1x1 + b2x2 - a1y1 - a2y2) >> 14,
    rounded, saturated to ACC_BITS. Returns (output, saturation_count)."""
    hi, lo = 2 ** (ACC_BITS - 1) - 1, -(2 ** (ACC_BITS - 1))
    cur = [int(v) << GUARD for v in x]
    sats = 0
    for b0, b1, b2, a0, a1, a2 in (tuple(int(c) for c in s) for s in qsos):
        assert a0 == 1 << COEF_FRAC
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


# ----------------------------------------------------------------- metrics
def _psd(y, skip=400):
    f, p = signal.welch(y[skip:].astype(float), FS, window="hann", nperseg=2048)
    return f, p, f[1] - f[0]


def tone_power(f, p, df, f0):
    """Net tone power: PSD sum within +/-1 kHz minus local noise floor."""
    m = np.abs(f - f0) <= 1000
    near = (np.abs(f - f0) > 2000) & (np.abs(f - f0) < 8000)
    floor = np.median(p[near])
    return max(p[m].sum() * df - floor * m.sum() * df, 1e-30), floor


def inband_snr_db(y):
    f, p, df = _psd(y)
    ps, _ = tone_power(f, p, df, F_TARGET)
    nm = (f >= BAND[0]) & (f <= BAND[1]) & (np.abs(f - F_TARGET) > 2500)
    pn = p[nm].mean() * (BAND[1] - BAND[0])          # noise over the full 20 kHz band
    return 10 * np.log10(ps / pn)


def rejection_db(y, tones):
    """Measured rejection of each interferer vs the 35 kHz tone (input-referred)."""
    f, p, df = _psd(y)
    amp = dict(tones)
    p35, _ = tone_power(f, p, df, F_TARGET)
    res = {}
    for f0, a in tones:
        if f0 == F_TARGET:
            continue
        pf, _ = tone_power(f, p, df, f0)
        res[f0] = 10 * np.log10((p35 / amp[F_TARGET] ** 2) / (pf / a ** 2))
    return res


def analytic_response(sos_float, freqs):
    _, h = signal.sosfreqz(sos_float, worN=freqs, fs=FS)
    return 20 * np.log10(np.abs(h) + 1e-30)


# -------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ms", type=float, default=20.0, help="simulated duration")
    ap.add_argument("--out", default="/mnt/user-data/outputs")
    ap.add_argument("--bits", default=None,
                    help=".npy of captured PDM bits as +/-1 (skips the modulator)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    if a.bits:
        bits = np.load(a.bits).astype(np.int64)
        print(f"Loaded {len(bits)} captured PDM bits (tone metrics need your own stimulus).")
        peak = float("nan")
    else:
        n = int(a.ms * 1e-3 * FS_PDM)
        bits, peak = sigma_delta_2nd(make_input(n, TONES))
        print(f"Modulator: {n} bits, peak integrator = {peak:.2f} "
              f"(very large values mean the loop is overloaded)")

    # ---- 1. CIC order sweep (butter n=2, fixed-point) -------------------
    base = ("butter", 2)
    qbase = quantize_sos(design(base))
    print(f"\nBaseline filter {base}: max pole radius after Q3.14 = {pole_radius(qbase):.5f}")
    print("\n[1] CIC order sweep  (fixed-point biquads, 2 sections)")
    print(" N | CIC bits | 35k SNR (dB) | 3k rej (dB) | 15k rej (dB) | sat")
    results = {}
    for N in (1, 2, 3, 4, 5):
        c = cic_decimate(bits, N)
        y, sats = biquad_fixed(c, qbase)
        rj = rejection_db(y, TONES)
        results[N] = (c, y)
        print(f" {N} |   {1 + 3 * N:2d}     |    {inband_snr_db(y):6.1f}    |"
              f"   {rj[3000]:6.1f}    |    {rj[15000]:6.1f}    | {sats}")

    # ---- 2. filter variants (analytic, quantized coefficients) ----------
    print("\n[2] Filter variants  (analytic, Q3.14 coefficients, relative to gain @ 35 kHz)")
    variants = [("butter", 2), ("butter", 3), ("butter", 4), ("cheby1", 3)]
    probe = np.array([3e3, 10e3, 15e3, 20e3, 25e3, 35e3, 45e3])
    print(" filter        | sections | DSP@160cyc | " +
          " | ".join(f"{int(f/1e3):>3d}k" for f in probe))
    curves = {}
    for v in variants:
        sos = design(v)
        qs = quantize_sos(sos)
        qf = qs / 2 ** COEF_FRAC
        resp = analytic_response(qf, probe)
        resp -= resp[5]
        dsps = int(np.ceil(3 * len(sos) * 16 / 160))   # <=3 mults/biquad (2 feedback + 1 shared feed-forward), 16 ch, 160 cycles
        print(f" {v[0]:>6s} n={v[1]}  |    {len(sos)}     |     {dsps}      | " +
              " | ".join(f"{r:4.0f}" for r in resp) +
              f"   (pole r={pole_radius(qs):.4f})")
        curves[v] = analytic_response(qf, np.linspace(1e3, 100e3, 800)) - resp[5]

    # ---- 3. float vs fixed check ---------------------------------------
    c4, y4 = results[4]
    y4f = signal.sosfilt(design(base), c4.astype(float))
    err = y4[400:] / 2 ** GUARD - y4f[400:]
    print(f"\n[3] Fixed vs float biquad (N=4): rms error = {np.sqrt(np.mean(err**2)):.3f} LSB, "
          f"signal rms = {np.sqrt(np.mean(y4f[400:]**2)) :.1f} LSB")

    # ---- 4. golden vectors ---------------------------------------------
    gdir = os.path.join(a.out, "golden")
    os.makedirs(gdir, exist_ok=True)
    with open(os.path.join(gdir, "pdm_bits.hex"), "w") as fh:
        fh.writelines(f"{1 if b > 0 else 0:x}\n" for b in bits)
    with open(os.path.join(gdir, "cic_n4_out.hex"), "w") as fh:
        fh.writelines(f"{int(v) & 0x3FFF:04x}\n" for v in c4)          # 14-bit signed
    with open(os.path.join(gdir, "biquad_out.hex"), "w") as fh:
        fh.writelines(f"{int(v) & 0x3FFFF:05x}\n" for v in y4)         # 18-bit signed
    with open(os.path.join(gdir, "biquad_coeffs.txt"), "w") as fh:
        fh.write("# Q3.14 ints. Feedback taps are NEGATED sos a1,a2: y += fb1*y[n-1] + fb2*y[n-2]\n")
        for i, (b0, b1, b2, a0, a1, a2) in enumerate(qbase):
            fh.write(f"sec{i}: b0={b0} b1={b1} b2={b2} fb1={-a1} fb2={-a2}\n")
    print(f"\nGolden vectors written to {gdir}")

    # ---- 5. plots -------------------------------------------------------
    plt.rcParams.update({"font.size": 10, "axes.titleweight": "bold"})
    fig, ax = plt.subplots(2, 2, figsize=(13, 8.5))

    f0_, p0_ = signal.welch(bits.astype(float), FS_PDM, nperseg=8192)
    ax[0, 0].semilogx(f0_[1:], 10 * np.log10(p0_[1:] + 1e-14), color="gray")
    ax[0, 0].axvline(F_TARGET, color=PAL[3], ls="--", label="35 kHz")
    ax[0, 0].set(title="Raw PDM bitstream (4.8 MHz)", xlabel="Hz", ylabel="PSD dB/Hz")
    ax[0, 0].legend()

    for N, col in zip((2, 3, 4), (PAL[1], PAL[0], PAL[2])):
        f_, p_, _ = _psd(results[N][0])
        ax[0, 1].plot(f_ / 1e3, 10 * np.log10(p_ / p_.max() + 1e-14), color=col, label=f"CIC N={N}")
    ax[0, 1].axvspan(*(b / 1e3 for b in BAND), color=PAL[2], alpha=0.12, label="25-45 kHz")
    ax[0, 1].set(title="After CIC (600 kHz): order comparison", xlabel="kHz",
                 ylabel="PSD (rel. to peak, dB)")
    ax[0, 1].legend()

    f_, p_, _ = _psd(y4)
    ax[1, 0].plot(f_ / 1e3, 10 * np.log10(p_ / p_.max() + 1e-14), color=PAL[0])
    for f0, _ in TONES:
        ax[1, 0].axvline(f0 / 1e3, color=PAL[3], ls=":", lw=1)
    ax[1, 0].set(title="After fixed-point biquads (N=4): tones at 3, 15, 35 kHz",
                 xlabel="kHz", ylabel="PSD (rel. to peak, dB)", xlim=(0, 100))

    ls = ["-", "--", "-.", ":"]
    for (v, resp), l, col in zip(curves.items(), ls, PAL):
        ax[1, 1].plot(np.linspace(1, 100, 800), resp, ls=l, color=col,
                      label=f"{v[0]} n={v[1]} ({len(design(v))} sections)")
    ax[1, 1].axvspan(*(b / 1e3 for b in BAND), color=PAL[2], alpha=0.12)
    ax[1, 1].set(title="Bandpass magnitude (Q3.14 coeffs)", xlabel="kHz", ylabel="dB",
                 ylim=(-80, 5))
    ax[1, 1].legend(fontsize=8)

    for axx in ax.flat:
        axx.spines["top"].set_visible(False)
        axx.spines["right"].set_visible(False)
        axx.grid(alpha=0.3)
    plt.tight_layout()
    png = os.path.join(a.out, "pdm_chain_sim.png")
    plt.savefig(png, dpi=140)
    print(f"Plot saved: {png}")


if __name__ == "__main__":
    main()
