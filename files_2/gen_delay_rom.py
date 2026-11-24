#!/usr/bin/env python3
"""Generates 64-entry 112-bit packed steering delay ROM (delay_rom.hex) for beamformer_grid.v."""
import os
import sys

base_dir = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(base_dir, "..", "files"))

from beamformer_model import DEFAULT_FOV_DEG, FS, RADIUS, compute_grid_delay_table, get_mic_positions


def generate_delay_rom(out_path, rows=8, cols=8, fov_deg=DEFAULT_FOV_DEG, radius=RADIUS, fs=FS):
    mic_pos = get_mic_positions(16, radius=radius)
    table = compute_grid_delay_table(mic_pos, rows=rows, cols=cols, fov_deg=fov_deg, fs=fs)
    with open(out_path, "w") as f:
        for row in table:
            packed = 0
            for m, d in enumerate(row):
                assert 0 <= int(d) < 128, f"Delay {d} out of 7-bit unsigned range"
                packed |= (int(d) & 0x7F) << (m * 7)
            f.write(f"{packed:028x}\n")
    return table


if __name__ == "__main__":
    out_file = os.path.join(base_dir, "delay_rom.hex")
    tbl = generate_delay_rom(out_file)
    print(f"Wrote {len(tbl)} entries to {out_file} (max delay = {tbl.max()} samples)")
