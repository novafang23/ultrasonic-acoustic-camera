#!/usr/bin/env python3
"""Standalone RTL bit-exact verification runner.

Runs all 3 Verilog testbenches:
  1. sim/tb_frontend.v (ENABLE_CIC_COMP=0 and 1, bit-exact vs Python DSP)
  2. sim/tb_beamformer.v (11x11 snapshot beamformer on-axis)
  3. sim/tb_system_e2e.v (DDR PDM -> front-end -> beamformer -> CRC-16 UART v2 -> parser)

Gracefully reports SKIPPED if Icarus Verilog (iverilog/vvp) is not installed on PATH.
"""
import math
import os
import shutil
import subprocess
import sys
import tempfile
import numpy as np

_SIM_DIR = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.abspath(os.path.join(_SIM_DIR, ".."))
_DSP_DIR = os.path.join(_ROOT, "dsp")
_HOST_DIR = os.path.join(_ROOT, "host")
_RTL_DIR = os.path.join(_ROOT, "rtl")
sys.path.insert(0, _DSP_DIR)
sys.path.insert(0, _HOST_DIR)

import beamformer_model as bm
import cic_droop_comp as cicc
import pdm_chain_sim as S
from uart_stream_rx import FRAME_SIZE, AcousticFrameParser


def _run_frontend_case(enable_comp: int, nb: int = 4000):
    ns = nb // 8
    qb = S.quantize_sos(S.design(("butter", 2)))
    bits_list, cic_list, pcm_list = [], [], []
    for m in range(16):
        b, _ = S.sigma_delta_2nd(S.make_input(nb, S.TONES, seed=100 + m))
        c = S.cic_decimate(b, 4)
        c_in = cicc.cic_compensate_fixed(c) if enable_comp else c
        y, sats = S.biquad_fixed(c_in, qb)
        assert sats == 0
        bits_list.append(b)
        cic_list.append(c)
        pcm_list.append(y)

    with tempfile.TemporaryDirectory() as tmpdir:
        with open(os.path.join(tmpdir, "pdm16.hex"), "w", encoding="utf-8") as f:
            for n in range(nb):
                w = sum((1 if bits_list[m][n] > 0 else 0) << m for m in range(16))
                f.write(f"{w:04x}\n")
        with open(os.path.join(tmpdir, "exp_cic0.hex"), "w", encoding="utf-8") as f:
            f.writelines(f"{int(v) & 0x3FFF:04x}\n" for v in cic_list[0])
        with open(os.path.join(tmpdir, "exp_pcm.hex"), "w", encoding="utf-8") as f:
            for k in range(ns):
                for m in range(16):
                    f.write(f"{int(pcm_list[m][k]) & 0x3FFFF:05x}\n")

        vvp_bin = os.path.join(tmpdir, f"sim_fe_{enable_comp}.vvp")
        comp = subprocess.run(
            [
                "iverilog", "-g2012",
                f"-Ptb_frontend.ENABLE_CIC_COMP={enable_comp}",
                "-o", vvp_bin,
                os.path.join(_SIM_DIR, "tb_frontend.v"),
                os.path.join(_RTL_DIR, "pdm_chain_frontend.v"),
                os.path.join(_RTL_DIR, "biquad_state_ram.v"),
                os.path.join(_RTL_DIR, "cic_compensator.v"),
            ],
            capture_output=True, text=True,
        )
        assert comp.returncode == 0, f"iverilog failed:\n{comp.stderr}\n{comp.stdout}"
        sim = subprocess.run(["vvp", vvp_bin], capture_output=True, text=True, cwd=tmpdir)
        assert sim.returncode == 0, f"vvp failed:\n{sim.stderr}\n{sim.stdout}"
        assert "RESULT: PASS (bit-exact)" in sim.stdout, sim.stdout
        print(f"[PASS] frontend ENABLE_CIC_COMP={enable_comp}: {sim.stdout.strip().splitlines()[-1]}")


def _run_system_e2e_case(nb: int = 16000):
    target_theta, target_phi = 12.0, -8.0
    mics = bm.get_mic_positions(16)
    t = np.arange(nb) / S.FS_PDM
    rng = np.random.default_rng(77)
    source = 0.28 * np.sin(2.0 * np.pi * 35_000.0 * t) + 0.20 * np.sin(2.0 * np.pi * 3_000.0 * t)
    u = np.array([
        math.sin(math.radians(target_theta)) * math.cos(math.radians(target_phi)),
        math.sin(math.radians(target_phi)),
        math.cos(math.radians(target_theta)) * math.cos(math.radians(target_phi)),
    ])
    adv_sec = (mics @ u) / bm.SPEED_OF_SOUND
    lag_pdm = np.round((np.max(adv_sec) - adv_sec) * S.FS_PDM).astype(int)
    bits_16 = np.empty((16, nb), dtype=np.int64)
    for m in range(16):
        lag = int(lag_pdm[m])
        sig = np.zeros(nb, dtype=np.float64)
        if lag < nb:
            sig[lag:] = source[: nb - lag]
        sig += rng.normal(0.0, 0.015, nb)
        bits_16[m], _ = S.sigma_delta_2nd(sig)

    with tempfile.TemporaryDirectory() as tmpdir:
        with open(os.path.join(tmpdir, "e2e_pdm16.hex"), "w", encoding="utf-8") as f:
            for n in range(nb):
                w = sum((1 if bits_16[m, n] > 0 else 0) << m for m in range(16))
                f.write(f"{w:04x}\n")
        shutil.copy(os.path.join(_RTL_DIR, "delay_rom.hex"), os.path.join(tmpdir, "delay_rom.hex"))
        vvp_bin = os.path.join(tmpdir, "sim_e2e.vvp")
        rtl_srcs = [
            os.path.join(_SIM_DIR, "tb_system_e2e.v"),
            os.path.join(_RTL_DIR, "acoustic_camera_top.v"),
            os.path.join(_RTL_DIR, "pdm_rx.v"),
            os.path.join(_RTL_DIR, "synth_pdm_bist.v"),
            os.path.join(_RTL_DIR, "pdm_chain_frontend.v"),
            os.path.join(_RTL_DIR, "biquad_state_ram.v"),
            os.path.join(_RTL_DIR, "cic_compensator.v"),
            os.path.join(_RTL_DIR, "snapshot_beamformer.v"),
            os.path.join(_RTL_DIR, "uart_frame_tx.v"),
        ]
        comp = subprocess.run(["iverilog", "-g2012", "-o", vvp_bin] + rtl_srcs, capture_output=True, text=True)
        assert comp.returncode == 0, f"iverilog e2e failed:\n{comp.stderr}\n{comp.stdout}"
        sim = subprocess.run(["vvp", vvp_bin], capture_output=True, text=True, cwd=tmpdir)
        assert sim.returncode == 0, f"vvp e2e failed:\n{sim.stderr}\n{sim.stdout}"
        assert "E2E_RESULT=PASS" in sim.stdout, sim.stdout

        with open(os.path.join(tmpdir, "e2e_uart_rx.hex"), encoding="utf-8") as fh:
            raw_bytes = bytes(int(ln.strip(), 16) for ln in fh if ln.strip())
        assert len(raw_bytes) == FRAME_SIZE, f"Expected {FRAME_SIZE} UART bytes, got {len(raw_bytes)}"
        parser = AcousticFrameParser()
        frames = parser.feed_bytes(raw_bytes)
        assert len(frames) == 1 and parser.crc_errors == 0, f"frames={len(frames)}, crc_errors={parser.crc_errors}"
        grid_db = frames[0]["db"].reshape(bm.DEFAULT_ROWS, bm.DEFAULT_COLS)
        tg, pg = bm.grid_angles(bm.DEFAULT_ROWS, bm.DEFAULT_COLS, bm.DEFAULT_FOV_DEG)
        pr, pc = np.unravel_index(np.argmax(grid_db), grid_db.shape)
        est_t, est_p = float(tg[pc]), float(pg[pr])
        assert abs(est_t - target_theta) <= 4.0 and abs(est_p - target_phi) <= 4.0, (
            f"Peak ({est_t}, {est_p}) too far from ({target_theta}, {target_phi})"
        )
        print(f"[PASS] system_e2e DDR PDM -> UART CRC-16: peak=({est_t:+.1f}, {est_p:+.1f}) deg")


def main():
    if shutil.which("iverilog") is None or shutil.which("vvp") is None:
        print("SKIP: iverilog/vvp not found on PATH; run tests/test_rtl_static.py for static audit.")
        return 0
    _run_frontend_case(0)
    _run_frontend_case(1)
    with tempfile.TemporaryDirectory() as tmpdir:
        shutil.copy(os.path.join(_RTL_DIR, "delay_rom.hex"), os.path.join(tmpdir, "delay_rom.hex"))
        vvp_bin = os.path.join(tmpdir, "sim_bf.vvp")
        comp = subprocess.run(
            [
                "iverilog", "-g2012", "-o", vvp_bin,
                os.path.join(_SIM_DIR, "tb_beamformer.v"),
                os.path.join(_RTL_DIR, "snapshot_beamformer.v"),
            ],
            capture_output=True, text=True,
        )
        assert comp.returncode == 0, comp.stderr
        sim = subprocess.run(["vvp", vvp_bin], capture_output=True, text=True, cwd=tmpdir)
        assert "SNAPSHOT_BEAMFORMER: PASS" in sim.stdout, sim.stdout
        print("[PASS] snapshot_beamformer 11x11 on-axis")
    _run_system_e2e_case()
    print("ALL RTL SIMULATIONS PASSED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
