#!/usr/bin/env python3
"""Generates rtl/delay_rom.hex and publication-quality DSP/beampattern plots for docs/images/."""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import signal

_DSP_DIR = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.abspath(os.path.join(_DSP_DIR, ".."))
if _DSP_DIR not in sys.path:
    sys.path.insert(0, _DSP_DIR)

import beamformer_model as bm
import cic_droop_comp as cicc
import pdm_chain_sim as pdm


def make_dsp_plot(out_path):
    nb = int(0.02 * pdm.FS_PDM)
    bits, _ = pdm.sigma_delta_2nd(pdm.make_input(nb, pdm.TONES, seed=42))
    cic_out = pdm.cic_decimate(bits, N=4)
    comp_coeffs = cicc.design_cic_compensator(N=4, R=8, fs=pdm.FS)
    cic_comp = cicc.cic_compensate_fixed(cic_out, h0=comp_coeffs["h0"], h1=comp_coeffs["h1"], shift=comp_coeffs["shift"])
    qb = pdm.quantize_sos(pdm.design(("butter", 2)))
    pcm_out, sats = pdm.biquad_fixed(cic_comp, qb)
    assert sats == 0

    fig, ax = plt.subplots(2, 2, figsize=(12.5, 8.2))
    fig.patch.set_facecolor("#0f172a")
    for a in ax.flat:
        a.set_facecolor("#1e293b")
        a.tick_params(colors="#cbd5e1")
        for sp in ("bottom", "left"):
            a.spines[sp].set_color("#475569")
        for sp in ("top", "right"):
            a.spines[sp].set_visible(False)
        a.grid(alpha=0.22, color="#94a3b8")

    # 1. Raw PDM spectrum
    f0, p0 = signal.welch(bits.astype(float), pdm.FS_PDM, nperseg=8192)
    ax[0, 0].semilogx(f0[1:], 10 * np.log10(p0[1:] + 1e-14), color="#94a3b8", lw=1.1)
    ax[0, 0].axvline(pdm.F_TARGET, color="#f97316", ls="--", lw=1.4, label="35 kHz ultrasonic target")
    ax[0, 0].set_title("1. Raw 1-Bit PDM Bitstream (4.8 MHz)", color="#f8fafc", fontweight="bold")
    ax[0, 0].set_xlabel("Frequency (Hz)", color="#cbd5e1")
    ax[0, 0].set_ylabel("PSD (dB/Hz)", color="#cbd5e1")
    ax[0, 0].legend(facecolor="#0f172a", edgecolor="#334155", labelcolor="#f8fafc", fontsize=9)

    # 2. CIC droop vs 3-tap CSD compensator
    freqs = np.linspace(1_000, 60_000, 400)
    h_cic = cicc.cic_magnitude(freqs, N=4, R=8, fs=pdm.FS)
    w = 2.0 * np.pi * freqs / pdm.FS
    h_comp = (comp_coeffs["h1"] + 2 * comp_coeffs["h0"] * np.cos(w)) / (1 << comp_coeffs["shift"])
    cic_db = 20 * np.log10(h_cic / np.max(h_cic))
    comp_db = 20 * np.log10((h_cic * h_comp) / np.max(h_cic * h_comp))
    ripple = cicc.apply_compensator(comp_coeffs, N=4, R=8, fs=pdm.FS)
    ax[0, 1].plot(freqs / 1e3, cic_db, color="#f59e0b", ls="--", lw=1.8, label="Uncompensated CIC N=4")
    ax[0, 1].plot(freqs / 1e3, comp_db, color="#22c55e", lw=2.0, label=f"CIC + [-11, 86, -11]/64 ({ripple:.3f} dB ripple)")
    ax[0, 1].axvspan(25, 45, color="#22c55e", alpha=0.14, label="25-45 kHz passband")
    ax[0, 1].set_title("2. Zero-DSP CIC Droop Compensation", color="#f8fafc", fontweight="bold")
    ax[0, 1].set_xlabel("Frequency (kHz)", color="#cbd5e1")
    ax[0, 1].set_ylabel("Magnitude (dB)", color="#cbd5e1")
    ax[0, 1].set_ylim(-2.5, 0.3)
    ax[0, 1].legend(facecolor="#0f172a", edgecolor="#334155", labelcolor="#f8fafc", fontsize=8.5)

    # 3. Output PSD after fixed-point biquads
    f_out, p_out, _ = pdm._psd(pcm_out)
    ax[1, 0].plot(f_out / 1e3, 10 * np.log10(p_out / p_out.max() + 1e-14), color="#38bdf8", lw=1.4)
    for ft, _ in pdm.TONES:
        ax[1, 0].axvline(ft / 1e3, color="#f97316", ls=":", lw=1.2)
    snr = pdm.inband_snr_db(pcm_out)
    rej = pdm.rejection_db(pcm_out, pdm.TONES)
    ax[1, 0].text(
        0.97, 0.90,
        f"SNR(35k): {snr:.1f} dB\n3 kHz rej: {rej[3000]:.1f} dB\n15 kHz rej: {rej[15000]:.1f} dB",
        transform=ax[1, 0].transAxes, ha="right", va="top", color="#f8fafc", fontsize=9,
        bbox=dict(boxstyle="round,pad=0.4", facecolor="#0f172a", edgecolor="#334155"),
    )
    ax[1, 0].set_title("3. Output Spectrum (1-DSP Q3.14 Biquad Cascade)", color="#f8fafc", fontweight="bold")
    ax[1, 0].set_xlabel("Frequency (kHz)", color="#cbd5e1")
    ax[1, 0].set_ylabel("PSD (dB rel. peak)", color="#cbd5e1")
    ax[1, 0].set_xlim(0, 100)

    # 4. Mitchell log2 compression accuracy
    p_true = np.logspace(0, 10.5, 400).astype(np.int64)
    codes = bm.mitchell_log2_u16_vec(p_true)
    db_true = 10 * np.log10(p_true)
    db_hat = bm.decode_log2_u16_db(codes)
    err_db = db_hat - db_true
    ax[1, 1].plot(db_true, err_db, color="#a78bfa", lw=1.5, label=f"Max |err| = {np.max(np.abs(err_db)):.3f} dB")
    ax[1, 1].axhline(0.0, color="#64748b", ls="--", lw=1.0)
    ax[1, 1].set_title("4. 16-Bit Log-Float Precision (>105 dB Range)", color="#f8fafc", fontweight="bold")
    ax[1, 1].set_xlabel("True Input Power (dB)", color="#cbd5e1")
    ax[1, 1].set_ylabel("Quantization Error (dB)", color="#cbd5e1")
    ax[1, 1].set_ylim(-0.02, 0.02)
    ax[1, 1].legend(facecolor="#0f172a", edgecolor="#334155", labelcolor="#f8fafc", fontsize=9)

    plt.suptitle("Ultrasonic Front-End Fixed-Point DSP Chain Verification", color="#f8fafc", fontsize=14, fontweight="bold", y=0.99)
    plt.tight_layout(rect=[0, 0, 1, 0.96])
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    plt.savefig(out_path, dpi=150, facecolor=fig.get_facecolor())
    plt.close(fig)


def _beam_map_db(mics, rows, cols, fov_deg, freqs, tgt_t, tgt_p):
    tbl = bm.compute_grid_delay_table(mics, rows=rows, cols=cols, fov_deg=fov_deg)
    arr = bm.simulate_wavefront_continuous(mics, tgt_t, tgt_p, freqs, 512, fs=bm.FS)
    e = np.array([np.mean(bm.delay_and_sum(arr, d)[100:] ** 2) for d in tbl]).reshape(rows, cols)
    e_db = 10 * np.log10(np.maximum(e, 1e-12) / np.max(e))
    return e_db


def make_beampattern_plot(out_path):
    m_old = bm.get_uca_positions(16)
    m_new = bm.get_vogel_spiral_positions(16)
    bb_freqs = np.linspace(25_000, 45_000, 9)

    cases = [
        ("Legacy Ring 8x8 @ 45 kHz (0, 0)\n[On-axis blind spot!]", m_old, 8, 8, [45_000], 0.0, 0.0),
        ("Vogel Spiral 11x11 @ 45 kHz (0, 0)\n[Exact center pixel]", m_new, 11, 11, [45_000], 0.0, 0.0),
        ("Vogel Spiral 11x11 @ Broadband\n25-45 kHz Leak (+12, -8)", m_new, 11, 11, bb_freqs, 12.0, -8.0),
    ]

    fig, axes = plt.subplots(1, 4, figsize=(16.5, 4.4))
    fig.patch.set_facecolor("#0f172a")

    # Panel 0: Physical mic coordinates
    a0 = axes[0]
    a0.set_facecolor("#1e293b")
    th = np.linspace(0, 2 * np.pi, 200)
    a0.plot(45 * np.cos(th), 45 * np.sin(th), color="#64748b", lw=1.2, label="Board Ø90mm")
    a0.plot(16 * np.cos(th), 16 * np.sin(th), color="#94a3b8", ls="--", lw=1.0, label="Lens Ø32mm")
    a0.scatter(m_old[:, 0] * 1e3, m_old[:, 1] * 1e3, s=28, facecolors="none", edgecolors="#f59e0b", lw=1.2, label="Legacy UCA")
    a0.scatter(m_new[:, 0] * 1e3, m_new[:, 1] * 1e3, s=46, c="#38bdf8", edgecolors="#0f172a", lw=0.6, label="Vogel Spiral")
    for p_idx in range(8):
        p0 = m_new[2 * p_idx] * 1e3
        p1 = m_new[2 * p_idx + 1] * 1e3
        a0.plot([p0[0], p1[0]], [p0[1], p1[1]], color="#38bdf8", alpha=0.45, lw=1.1)
    a0.set_aspect("equal")
    a0.set_xlim(-48, 48)
    a0.set_ylim(-48, 48)
    a0.set_title("16-Mic Geometry & DATA Pairing", color="#f8fafc", fontweight="bold", fontsize=10.5)
    a0.set_xlabel("X (mm)", color="#cbd5e1")
    a0.set_ylabel("Y (mm)", color="#cbd5e1")
    a0.tick_params(colors="#cbd5e1")
    a0.legend(loc="lower center", fontsize=7.5, facecolor="#0f172a", edgecolor="#334155", labelcolor="#f8fafc", ncol=2)

    im = None
    for idx, (title, mics, r, c, fr, tt, tp) in enumerate(cases, start=1):
        ax = axes[idx]
        e_db = _beam_map_db(mics, r, c, 40.0, fr, tt, tp)
        pr, pc = np.unravel_index(np.argmax(e_db), e_db.shape)
        tg, pg = bm.grid_angles(r, c, 40.0)
        err = float(np.hypot(tg[pc] - tt, pg[pr] - tp))
        mask = np.ones((r, c), dtype=bool)
        mask[max(0, pr - 1):min(r, pr + 2), max(0, pc - 1):min(c, pc + 2)] = False
        psl = float(np.max(e_db[mask]))

        im = ax.imshow(
            e_db, extent=[-20, 20, -20, 20], origin="upper", cmap="inferno",
            vmin=-15.0, vmax=0.0, interpolation="bicubic",
        )
        ax.scatter([tt], [tp], marker="o", s=95, facecolors="none", edgecolors="#22c55e", lw=1.8, label="True source")
        ax.scatter([tg[pc]], [pg[pr]], marker="+", s=110, c="#ffffff", lw=1.8, label="Detected")
        ax.set_title(title, color="#f8fafc", fontweight="bold", fontsize=10)
        ax.set_xlabel("Azimuth θ (deg)", color="#cbd5e1")
        ax.set_ylabel("Elevation φ (deg)", color="#cbd5e1")
        ax.tick_params(colors="#cbd5e1")
        ax.text(
            0.03, 0.04, f"Err: {err:.1f}° | PSL: {psl:.1f} dB",
            transform=ax.transAxes, color="#f8fafc", fontsize=8.5,
            bbox=dict(boxstyle="round,pad=0.3", facecolor="#0f172a", alpha=0.82, edgecolor="#334155"),
        )
        ax.legend(loc="upper right", fontsize=7.5, facecolor="#0f172a", edgecolor="#334155", labelcolor="#f8fafc")

    fig.subplots_adjust(left=0.045, right=0.905, top=0.83, bottom=0.14, wspace=0.28)
    cax = fig.add_axes([0.922, 0.16, 0.014, 0.65])
    cbar = fig.colorbar(im, cax=cax)
    cbar.set_label("Relative Beam Power (dB)", color="#cbd5e1")
    cbar.ax.yaxis.set_tick_params(color="#cbd5e1")
    plt.setp(plt.getp(cbar.ax.axes, "yticklabels"), color="#cbd5e1")

    fig.suptitle("Acoustic Array Upgrade: Legacy 8×8 Ring vs 11×11 Vogel Golden-Angle Spiral", color="#f8fafc", fontsize=13.5, fontweight="bold", y=0.97)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    plt.savefig(out_path, dpi=150, bbox_inches="tight", facecolor=fig.get_facecolor())
    plt.close(fig)


def main():
    rom_path = os.path.join(_ROOT, "rtl", "delay_rom.hex")
    tbl = bm.generate_delay_rom(rom_path)
    print(f"Generated {rom_path}: {tbl.shape[0]} pixels x {tbl.shape[1]} mics (max_delay={tbl.max()})")

    dsp_png = os.path.join(_ROOT, "docs", "images", "dsp_chain_analysis.png")
    make_dsp_plot(dsp_png)
    print(f"Generated {dsp_png}")

    bp_png = os.path.join(_ROOT, "docs", "images", "array_beampattern.png")
    make_beampattern_plot(bp_png)
    print(f"Generated {bp_png}")


if __name__ == "__main__":
    main()
