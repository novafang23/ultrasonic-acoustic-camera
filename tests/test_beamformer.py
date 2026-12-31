"""Continuous-time physics & fixed-point verification for the 11x11 Vogel spiral beamformer."""
import math
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
import numpy as np

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(_ROOT, "dsp"))

from beamformer_model import (
    DEFAULT_COLS,
    DEFAULT_FOV_DEG,
    DEFAULT_ROWS,
    FS,
    compute_grid_delay_table,
    decode_log2_u16_db,
    delay_and_sum,
    get_mic_positions,
    get_uca_positions,
    grid_angles,
    mitchell_log2_u16,
    mitchell_log2_u16_vec,
    simulate_wavefront_continuous,
    snapshot_beamform_frame,
)


class TestBeamformer(unittest.TestCase):
    def test_vogel_spiral_continuous_wavefront_all_frequencies_and_on_axis(self):
        mics = get_mic_positions(16)
        table = compute_grid_delay_table(mics, rows=DEFAULT_ROWS, cols=DEFAULT_COLS, fov_deg=DEFAULT_FOV_DEG, fs=FS)
        self.assertEqual(table.shape, (121, 16))
        self.assertTrue(np.all(table >= 0) and np.all(table < 64))

        tg, pg = grid_angles(DEFAULT_ROWS, DEFAULT_COLS, DEFAULT_FOV_DEG)
        # Odd grid must place exact (0, 0) center pixel at index 60!
        self.assertAlmostEqual(float(tg[5]), 0.0)
        self.assertAlmostEqual(float(pg[5]), 0.0)

        for freq in (25_000.0, 35_000.0, 40_000.0, 45_000.0):
            for tgt_t, tgt_p in [(0.0, 0.0), (12.0, -8.0), (-16.0, 12.0)]:
                arr = simulate_wavefront_continuous(mics, tgt_t, tgt_p, [freq], 512, fs=FS)
                grid = np.array([np.mean(delay_and_sum(arr, d)[100:] ** 2) for d in table]).reshape(11, 11)
                pr, pc = np.unravel_index(np.argmax(grid), grid.shape)
                err = math.hypot(float(tg[pc]) - tgt_t, float(pg[pr]) - tgt_p)
                self.assertLessEqual(err, 2.0, f"Miss @ {freq/1000:.0f} kHz tgt=({tgt_t},{tgt_p}) err={err:.2f} deg")

    def test_broadband_leak_beats_legacy_ring(self):
        bb_freqs = np.linspace(25_000, 45_000, 9)
        m_vogel = get_mic_positions(16)
        m_uca = get_uca_positions(16)
        t_v = compute_grid_delay_table(m_vogel, 11, 11, 40.0)
        t_u = compute_grid_delay_table(m_uca, 8, 8, 40.0)

        arr_v = simulate_wavefront_continuous(m_vogel, 0.0, 0.0, bb_freqs, 512, fs=FS)
        gv = np.array([np.mean(delay_and_sum(arr_v, d)[100:] ** 2) for d in t_v]).reshape(11, 11)
        mask = np.ones((11, 11), dtype=bool)
        mask[4:7, 4:7] = False
        psl_vogel = 10.0 * np.log10(np.max(gv[mask]) / np.max(gv))
        self.assertLess(psl_vogel, -8.5, f"Broadband PSL too high: {psl_vogel:.2f} dB")

        # Verify legacy 8x8 ring fails on-axis at 45 kHz whereas Vogel 11x11 succeeds
        arr_old = simulate_wavefront_continuous(m_uca, 0.0, 0.0, [45_000.0], 512, fs=FS)
        go = np.array([np.mean(delay_and_sum(arr_old, d)[100:] ** 2) for d in t_u]).reshape(8, 8)
        tgo, pgo = grid_angles(8, 8, 40.0)
        ro, co = np.unravel_index(np.argmax(go), go.shape)
        old_err = math.hypot(float(tgo[co]), float(pgo[ro]))
        self.assertGreater(old_err, 5.0, "Expected legacy 8x8 ring on-axis error at 45 kHz")

    def test_log_float_dynamic_range_and_accuracy(self):
        self.assertEqual(mitchell_log2_u16(0), 0)
        self.assertEqual(mitchell_log2_u16(1), 1 << 10)
        powers = np.logspace(0, 10.5, 500).astype(np.int64)
        codes = mitchell_log2_u16_vec(powers)
        self.assertTrue(np.all(np.diff(codes.astype(np.int32)) >= 0), "Encoding must be monotonic")
        err_db = np.abs(decode_log2_u16_db(codes) - 10.0 * np.log10(powers))
        self.assertLess(float(np.max(err_db)), 0.05, f"Max log-float err={np.max(err_db):.4f} dB")
        # Quiet 64 dB SPL (~100 PCM counts) must NOT quantize to zero!
        mics = get_mic_positions(16)
        table = compute_grid_delay_table(mics, 11, 11, 40.0)
        quiet = np.round(simulate_wavefront_continuous(mics, 0.0, 0.0, [35_000.0], 200) * 100.0).astype(np.int64)
        energies, _ = snapshot_beamform_frame(quiet, table, max_delay=64, integrate_len=128)
        self.assertGreater(int(energies[60]), 5000)

    def test_snapshot_beamformer_matches_delay_rom(self):
        rom_path = os.path.join(_ROOT, "rtl", "delay_rom.hex")
        with open(rom_path, encoding="utf-8") as fh:
            lines = [ln.strip() for ln in fh if ln.strip()]
        table = compute_grid_delay_table(get_mic_positions(16), 11, 11, 40.0)
        self.assertEqual(len(lines), 121)
        for idx, (ln, row) in enumerate(zip(lines, table)):
            val = int(ln, 16)
            decoded = [(val >> (m * 7)) & 0x7F for m in range(16)]
            self.assertEqual(decoded, list(row), f"ROM mismatch at pixel {idx}")

    @unittest.skipUnless(shutil.which("iverilog") and shutil.which("vvp"), "iverilog/vvp not installed")
    def test_verilog_snapshot_beamformer_sim(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            shutil.copy(os.path.join(_ROOT, "rtl", "delay_rom.hex"), os.path.join(tmpdir, "delay_rom.hex"))
            vvp_bin = os.path.join(tmpdir, "sim_bf.vvp")
            res = subprocess.run(
                [
                    "iverilog", "-g2012", "-o", vvp_bin,
                    os.path.join(_ROOT, "sim", "tb_beamformer.v"),
                    os.path.join(_ROOT, "rtl", "snapshot_beamformer.v"),
                ],
                capture_output=True, text=True,
            )
            self.assertEqual(res.returncode, 0, res.stderr)
            sim = subprocess.run(["vvp", vvp_bin], capture_output=True, text=True, cwd=tmpdir)
            self.assertIn("SNAPSHOT_BEAMFORMER: PASS", sim.stdout, sim.stdout)

    @unittest.skipUnless(shutil.which("iverilog") and shutil.which("vvp"), "iverilog/vvp not installed")
    def test_verilog_snapshot_beamformer_multiframe_no_channel_slip(self):
        tb_src = r"""
`timescale 1ns/1ps
module tb_bf_sync;
    reg clk = 1'b0;
    always #5.2083 clk = ~clk;
    reg rst_n = 1'b0;
    reg pcm_valid = 1'b0;
    reg [3:0] pcm_ch_idx = 4'd0;
    reg signed [17:0] pcm_out = 18'sd0;
    wire pixel_valid, frame_done;
    wire [6:0] pixel_idx;
    wire [15:0] pixel_energy, frame_id, peak_energy_out;

    snapshot_beamformer #(
        .NUM_MICS(16), .NUM_PIXELS(121), .DELAY_BITS(7), .DATA_WIDTH(18),
        .MAX_DELAY(64), .INTEGRATE_LOG2(7), .WARMUP_SAMPLES(4),
        .DELAY_ROM_FILE("delay_rom.hex")
    ) dut (
        .clk_96m(clk), .rst_n(rst_n),
        .pcm_valid(pcm_valid), .pcm_ch_idx(pcm_ch_idx), .pcm_out(pcm_out),
        .pixel_valid(pixel_valid), .pixel_idx(pixel_idx), .pixel_energy(pixel_energy),
        .frame_done(frame_done), .frame_id(frame_id), .peak_energy_out(peak_energy_out)
    );

    integer cyc_in_samp = 0, samp_num = 0, frame_cnt = 0, ch, errs = 0;
    integer ref_samp;
    always @(posedge clk) begin
        if (!rst_n) begin
            pcm_valid <= 1'b0; pcm_ch_idx <= 4'd0; pcm_out <= 18'sd0;
            cyc_in_samp <= 0; samp_num <= 0;
        end else begin
            pcm_valid <= 1'b0;
            if ((cyc_in_samp % 10) == 0 && cyc_in_samp < 160) begin
                pcm_valid <= 1'b1;
                pcm_ch_idx <= cyc_in_samp / 10;
                pcm_out <= (samp_num * 16) + (cyc_in_samp / 10);
            end
            if (cyc_in_samp == 159) begin
                cyc_in_samp <= 0;
                samp_num <= samp_num + 1;
            end else begin
                cyc_in_samp <= cyc_in_samp + 1;
            end
        end
    end

    always @(posedge clk) begin
        if (frame_done)
            frame_cnt <= frame_cnt + 1;
        if (frame_cnt == 1 && dut.state == 3'd1 && dut.wr_sample == 9'd1 && pcm_valid && pcm_ch_idx == 4'd0) begin
            ref_samp = dut.sample_ram[{4'd0, 8'd0}] / 16;
            for (ch = 0; ch < 16; ch = ch + 1) begin
                if ((dut.sample_ram[{ch[3:0], 8'd0}] / 16) != ref_samp || ref_samp < 1000)
                    errs = errs + 1;
            end
            if (errs == 0)
                $display("BF_SYNC_PASS frame2_idx0_samp=%0d", ref_samp);
            else
                $display("BF_SYNC_FAIL errs=%0d ref=%0d", errs, ref_samp);
            $finish;
        end
    end

    initial begin
        repeat (5) @(posedge clk); #1; rst_n = 1'b1;
        repeat (450000) @(posedge clk);
        $display("BF_SYNC_TIMEOUT");
        $finish;
    end
endmodule
"""
        with tempfile.TemporaryDirectory() as tmpdir:
            shutil.copy(os.path.join(_ROOT, "rtl", "delay_rom.hex"), os.path.join(tmpdir, "delay_rom.hex"))
            tb_path = os.path.join(tmpdir, "tb_bf_sync.v")
            with open(tb_path, "w", encoding="utf-8") as fh:
                fh.write(tb_src)
            vvp_bin = os.path.join(tmpdir, "sim_bf_sync.vvp")
            res = subprocess.run(
                [
                    "iverilog", "-g2012", "-o", vvp_bin,
                    tb_path, os.path.join(_ROOT, "rtl", "snapshot_beamformer.v"),
                ],
                capture_output=True, text=True,
            )
            self.assertEqual(res.returncode, 0, res.stderr)
            sim = subprocess.run(["vvp", vvp_bin], capture_output=True, text=True, cwd=tmpdir)
            self.assertIn("BF_SYNC_PASS", sim.stdout, sim.stdout)


if __name__ == "__main__":
    unittest.main()
