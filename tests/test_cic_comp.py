import os
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "files"))
import pdm_chain_sim as S
from cic_droop_comp import apply_compensator, cic_compensate_fixed, design_cic_compensator


class TestCICDroopComp(unittest.TestCase):
    def test_cic_passband_flatness(self):
        coeffs = design_cic_compensator(N=4, R=8, fs=600_000, f_pass=(25_000, 45_000))
        self.assertEqual(coeffs, {"h0": -11, "h1": 86, "h2": -11, "shift": 6})
        ripple_db = apply_compensator(coeffs, N=4, R=8, fs=600_000, f_pass=(25_000, 45_000))
        self.assertLess(ripple_db, 0.5, f"CIC passband droop exceeds 0.5 dB: {ripple_db:.3f} dB")

    def test_verilog_syntax_and_compilation(self):
        root = os.path.join(os.path.dirname(__file__), "..")
        v_file = os.path.join(root, "files_2", "cic_compensator.v")
        with tempfile.TemporaryDirectory() as tmpdir:
            vvp_out = os.path.join(tmpdir, "comp_test.vvp")
            res = subprocess.run(
                ["iverilog", "-g2012", "-o", vvp_out, v_file],
                capture_output=True,
                text=True,
            )
            self.assertEqual(res.returncode, 0, f"iverilog failed: {res.stderr}\n{res.stdout}")

    def test_frontend_16ch_cic_comp_bit_exact_no_ch0_skew(self):
        root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
        files2 = os.path.join(root, "files_2")
        nb = 3200  # 400 decimated samples per channel
        ns = nb // 8
        qb = S.quantize_sos(S.design(("butter", 2)))

        bits_list, pcm_list = [], []
        for m in range(16):
            b, _ = S.sigma_delta_2nd(S.make_input(nb, S.TONES, seed=200 + m))
            c = S.cic_decimate(b, 4)
            c_comp = cic_compensate_fixed(c)
            y, sats = S.biquad_fixed(c_comp, qb)
            self.assertEqual(sats, 0)
            bits_list.append(b)
            pcm_list.append(y)

        with tempfile.TemporaryDirectory() as tmpdir:
            pdm_hex = os.path.join(tmpdir, "pdm16.hex")
            pcm_hex = os.path.join(tmpdir, "exp_pcm_comp.hex")
            tb_v = os.path.join(tmpdir, "tb_comp.v")
            vvp_bin = os.path.join(tmpdir, "sim_comp.vvp")

            with open(pdm_hex, "w") as f:
                for n in range(nb):
                    w = sum((1 if bits_list[m][n] > 0 else 0) << m for m in range(16))
                    f.write(f"{w:04x}\n")

            with open(pcm_hex, "w") as f:
                for k in range(ns):
                    for m in range(16):
                        f.write(f"{int(pcm_list[m][k]) & 0x3FFFF:05x}\n")

            tb_src = f"""`timescale 1ns/1ps
module tb_comp;
    localparam NB = {nb};
    localparam NS = {ns};
    reg clk = 0; always #5.2083 clk = ~clk;
    reg rst_n = 0, pdm_valid_in = 0;
    reg [15:0] pdm_bits_in = 0;
    wire cic_valid, pcm_valid;
    wire signed [13:0] cic_ch0_dbg;
    wire [3:0] pcm_ch_idx;
    wire signed [17:0] pcm_out;

    pdm_chain_frontend #(.ENABLE_CIC_COMP(1)) dut (
        .clk_96m(clk), .rst_n(rst_n), .pdm_valid_in(pdm_valid_in),
        .pdm_bits_in(pdm_bits_in), .cic_valid(cic_valid), .cic_ch0_dbg(cic_ch0_dbg),
        .pcm_valid(pcm_valid), .pcm_ch_idx(pcm_ch_idx), .pcm_out(pcm_out)
    );

    reg [15:0] bits_mem [0:NB-1];
    reg [17:0] exp_pcm  [0:NS*16-1];
    integer pcm_err = 0, pcm_tot = 0, i, k;
    integer ch_n [0:15];

    initial begin
        $readmemh("pdm16.hex", bits_mem);
        $readmemh("exp_pcm_comp.hex", exp_pcm);
        for (i = 0; i < 16; i = i + 1) ch_n[i] = 0;
        repeat (5) @(posedge clk);
        rst_n = 1;
        repeat (5) @(posedge clk);
        for (k = 0; k < NB; k = k + 1) begin
            @(posedge clk); #1;
            pdm_valid_in = 1; pdm_bits_in = bits_mem[k];
            @(posedge clk); #1;
            pdm_valid_in = 0;
            repeat (18) @(posedge clk);
        end
        repeat (300) @(posedge clk);
        $display("COMP PCM all: %0d samples checked, %0d mismatches", pcm_tot, pcm_err);
        if (pcm_err == 0 && pcm_tot == NS*16) $display("COMP RESULT: PASS (bit-exact)");
        else $display("COMP RESULT: FAIL");
        $finish;
    end

    always @(posedge clk) if (pcm_valid) begin
        if (ch_n[pcm_ch_idx] < NS) begin
            pcm_tot = pcm_tot + 1;
            if (pcm_out !== exp_pcm[ch_n[pcm_ch_idx]*16 + pcm_ch_idx]) begin
                pcm_err = pcm_err + 1;
                if (pcm_err <= 5) $display("MISMATCH ch=%0d k=%0d got=%h exp=%h",
                    pcm_ch_idx, ch_n[pcm_ch_idx], pcm_out, exp_pcm[ch_n[pcm_ch_idx]*16 + pcm_ch_idx]);
            end
        end
        ch_n[pcm_ch_idx] = ch_n[pcm_ch_idx] + 1;
    end
endmodule
"""
            with open(tb_v, "w") as f:
                f.write(tb_src)

            comp = subprocess.run(
                [
                    "iverilog", "-g2012", "-o", vvp_bin, tb_v,
                    os.path.join(files2, "pdm_chain_frontend.v"),
                    os.path.join(files2, "biquad_state_ram.v"),
                    os.path.join(files2, "cic_compensator.v"),
                ],
                capture_output=True, text=True,
            )
            self.assertEqual(comp.returncode, 0, f"iverilog failed: {comp.stderr}\n{comp.stdout}")

            sim = subprocess.run(["vvp", vvp_bin], capture_output=True, text=True, cwd=tmpdir)
            self.assertEqual(sim.returncode, 0, f"vvp failed: {sim.stderr}\n{sim.stdout}")
            self.assertIn("COMP RESULT: PASS (bit-exact)", sim.stdout, sim.stdout)


if __name__ == "__main__":
    unittest.main()
