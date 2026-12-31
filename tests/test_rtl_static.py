"""Static RTL, Gowin rPLL, Tang Nano 20K constraint, and ROM consistency tests."""
import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
_RTL_DIR = os.path.join(_ROOT, "rtl")
_FPGA_DIR = os.path.join(_ROOT, "fpga", "tang_nano_20k")
_DSP_DIR = os.path.join(_ROOT, "dsp")
if _DSP_DIR not in sys.path:
    sys.path.insert(0, _DSP_DIR)

REQUIRED_RTL = [
    "tang_nano_20k_top.v",
    "tang_nano_20k_pll.v",
    "acoustic_camera_top.v",
    "pdm_rx.v",
    "synth_pdm_bist.v",
    "pdm_chain_frontend.v",
    "cic_compensator.v",
    "biquad_state_ram.v",
    "snapshot_beamformer.v",
    "uart_frame_tx.v",
]


class TestRTLStaticAndTangNano20K(unittest.TestCase):
    def test_all_rtl_modules_exist_and_balanced(self):
        for fname in REQUIRED_RTL:
            path = os.path.join(_RTL_DIR, fname)
            self.assertTrue(os.path.isfile(path), f"Missing RTL file: {path}")
            with open(path, encoding="utf-8") as fh:
                src = fh.read()
            self.assertIn("module ", src, fname)
            self.assertIn("endmodule", src, fname)

    def test_tang_nano_20k_rpll_exact_96mhz(self):
        with open(os.path.join(_RTL_DIR, "tang_nano_20k_pll.v"), encoding="utf-8") as fh:
            src = fh.read()
        f_in = float(re.search(r'\.FCLKIN\s*\("([\d.]+)"\)', src).group(1))
        idiv = int(re.search(r'\.IDIV_SEL\s*\((\d+)\)', src).group(1)) + 1
        fbdiv = int(re.search(r'\.FBDIV_SEL\s*\((\d+)\)', src).group(1)) + 1
        odiv = int(re.search(r'\.ODIV_SEL\s*\((\d+)\)', src).group(1))

        pfd = f_in / idiv
        clkout = pfd * fbdiv
        vco = clkout * odiv
        self.assertGreaterEqual(pfd, 3.0)
        self.assertLessEqual(pfd, 400.0)
        self.assertGreaterEqual(vco, 600.0)
        self.assertLessEqual(vco, 1200.0)
        self.assertIn(odiv, (2, 4, 8, 16, 32, 48, 64, 80, 96, 112, 128))
        self.assertAlmostEqual(clkout, 96.0, places=4)
        dyn_da = re.search(r'\.DYN_DA_EN\s*\("([^"]+)"\)', src).group(1)
        self.assertEqual(dyn_da, "false", "rPLL DYN_DA_EN must be false when dynamic ports are tied to 0")

    def test_tang_nano_20k_top_reset_tree_clean(self):
        with open(os.path.join(_RTL_DIR, "tang_nano_20k_top.v"), encoding="utf-8") as fh:
            top_src = fh.read()
        async_assign = re.search(r'wire\s+async_rst_n\s*=\s*([^;]+);', top_src).group(1)
        self.assertNotIn("soft_rst_req", async_assign, "soft_rst_req must not be gated into async_rst_n")
        self.assertNotIn("btn_rst", async_assign, "btn_rst must be synchronized rather than combinationally gated into async_rst_n")
        self.assertRegex(top_src, r'else\s+if\s*\(\s*soft_rst_req\s*\)\s*rst_sync\s*<=\s*2\'b00\s*;')
        with open(os.path.join(_RTL_DIR, "pdm_chain_frontend.v"), encoding="utf-8") as fh:
            fe_src = fh.read()
        self.assertNotIn("145 of 160", fe_src)
        self.assertNotIn("145 cycles / 160", fe_src)
        # Verify single native 18x18 multiplier register widths (no 20x18 DSP cascade)
        self.assertRegex(fe_src, r'reg\s+signed\s+\[17:0\]\s+mul_a_reg\s*;')
        self.assertRegex(fe_src, r'reg\s+signed\s+\[17:0\]\s+mul_b_reg\s*;')
        self.assertRegex(fe_src, r'reg\s+signed\s+\[35:0\]\s+mul_p_reg\s*;')

    def test_cst_unique_pins_and_match_top_ports(self):
        with open(os.path.join(_FPGA_DIR, "acoustic_camera.cst"), encoding="utf-8") as fh:
            cst = fh.read()
        locs = re.findall(r'IO_LOC\s+"([^"]+)"\s+(\d+)\s*;', cst)
        self.assertGreaterEqual(len(locs), 19)
        pins = [int(p) for _, p in locs]
        self.assertEqual(len(pins), len(set(pins)), f"Duplicate FPGA pin assignment: {locs}")
        # Verify critical Tang Nano 20K onboard pins
        pin_map = {name: int(p) for name, p in locs}
        self.assertEqual(pin_map["clk_27m"], 4)
        self.assertEqual(pin_map["uart_tx"], 69)
        self.assertEqual(pin_map["uart_rx"], 70)
        self.assertEqual(pin_map["btn_rst"], 88)
        self.assertEqual(pin_map["btn_mode"], 87)
        self.assertEqual([pin_map[f"led[{i}]"] for i in range(6)], [15, 16, 17, 18, 19, 20])

    def test_sdc_and_gowin_project_files_present(self):
        with open(os.path.join(_FPGA_DIR, "acoustic_camera.sdc"), encoding="utf-8") as fh:
            sdc = fh.read()
        self.assertIn("create_clock", sdc)
        self.assertIn("clk_96m", sdc)
        self.assertIn("pdm_clk", sdc)
        with open(os.path.join(_FPGA_DIR, "acoustic_camera.gprj"), encoding="utf-8") as fh:
            gprj = fh.read()
        self.assertIn("GW2AR-LV18QN88C8/I7", gprj)
        for fname in REQUIRED_RTL:
            self.assertIn(fname, gprj, f"{fname} missing from acoustic_camera.gprj")
        with open(os.path.join(_FPGA_DIR, "Makefile"), encoding="utf-8") as fh:
            mk = fh.read()
        for flag in ("--sspi_as_gpio", "--mspi_as_gpio", "--ready_as_gpio", "--done_as_gpio", "--pre-pack oss_constraints.py"):
            self.assertIn(flag, mk, f"OSS Makefile missing {flag}")
        self.assertTrue(os.path.isfile(os.path.join(_FPGA_DIR, "oss_constraints.py")))

    @unittest.skipUnless(shutil.which("iverilog") and shutil.which("vvp"), "iverilog/vvp not installed")
    def test_pdm_rx_late_sample_tap_modulo20_sim(self):
        tb_src = r"""
`timescale 1ns/1ps
module tb_pdm_rx_tap;
    parameter SAMPLE_TAP = 11;
    reg clk = 1'b0;
    always #5.2083 clk = ~clk;
    reg rst_n = 1'b0;
    wire pdm_clk_out, pdm_valid_out;
    wire [15:0] pdm_bits_out;
    reg [7:0] pdm_data_in = 8'h00;

    pdm_rx #(.SWAP_LR(0), .SAMPLE_TAP(SAMPLE_TAP)) dut (
        .clk_96m(clk), .rst_n(rst_n), .swap_lr_en(1'b0),
        .pdm_clk_out(pdm_clk_out), .pdm_data_in(pdm_data_in),
        .pdm_valid_out(pdm_valid_out), .pdm_bits_out(pdm_bits_out)
    );

    // Delayed microphone model: drives data 4 cycles (~41.7 ns) after each clock edge
    reg [3:0] clk_pipe = 4'b0000;
    always @(posedge clk) clk_pipe <= {clk_pipe[2:0], pdm_clk_out};
    wire delayed_clk = clk_pipe[3];
    // HIGH phase carries 8'hA5, LOW phase carries 8'h3C
    always @(*) pdm_data_in = delayed_clk ? 8'hA5 : 8'h3C;

    integer valids = 0, last_cyc = -1, cyc = 0, errs = 0, i;
    reg [15:0] expected;
    initial begin
        for (i = 0; i < 8; i = i + 1) begin
            expected[2*i]     = 8'hA5 >> i;
            expected[2*i + 1] = 8'h3C >> i;
        end
        repeat (3) @(posedge clk); #1; rst_n = 1'b1;
        repeat (160) begin
            @(posedge clk);
            cyc = cyc + 1;
            if (pdm_valid_out) begin
                valids = valids + 1;
                if (last_cyc >= 0 && (cyc - last_cyc) != 20)
                    errs = errs + 1;
                last_cyc = cyc;
                if (valids >= 2 && pdm_bits_out !== expected)
                    errs = errs + 1;
            end
        end
        if (valids >= 6 && errs == 0)
            $display("PDM_RX_TAP_PASS tap=%0d valids=%0d", SAMPLE_TAP, valids);
        else
            $display("PDM_RX_TAP_FAIL tap=%0d valids=%0d errs=%0d got=%h exp=%h", SAMPLE_TAP, valids, errs, pdm_bits_out, expected);
        $finish;
    end
endmodule
"""
        with tempfile.TemporaryDirectory() as tmpdir:
            tb_path = os.path.join(tmpdir, "tb_pdm_rx_tap.v")
            with open(tb_path, "w", encoding="utf-8") as fh:
                fh.write(tb_src)
            for tap in (9, 11, 12, 14):
                vvp_bin = os.path.join(tmpdir, f"sim_tap_{tap}.vvp")
                comp = subprocess.run(
                    [
                        "iverilog", "-g2012", f"-Ptb_pdm_rx_tap.SAMPLE_TAP={tap}",
                        "-o", vvp_bin, tb_path, os.path.join(_RTL_DIR, "pdm_rx.v"),
                    ],
                    capture_output=True, text=True,
                )
                self.assertEqual(comp.returncode, 0, comp.stderr)
                sim = subprocess.run(["vvp", vvp_bin], capture_output=True, text=True)
                self.assertIn(f"PDM_RX_TAP_PASS tap={tap}", sim.stdout, sim.stdout)

    def test_swap_lr_datasheet_default_and_cic_pipelined(self):
        # Knowles SPH0641LU4H-1: SELECT=GND (even ch) drives on FALLING edge -> SWAP_LR=1 default
        for fname, pat in (
            ("pdm_rx.v", r"parameter\s+SWAP_LR\s*=\s*1\b"),
            ("acoustic_camera_top.v", r"parameter\s+SWAP_LR\s*=\s*1\b"),
            ("tang_nano_20k_top.v", r"\.SWAP_LR\s*\(\s*1\s*\)"),
        ):
            with open(os.path.join(_RTL_DIR, fname), encoding="utf-8") as fh:
                self.assertRegex(fh.read(), pat, f"{fname} must default to SWAP_LR=1 (Knowles datasheet)")

        # CIC must pipeline all 4 integrators & 4 combs (no 4-deep combinational i1_nxt..i4_nxt chain)
        with open(os.path.join(_RTL_DIR, "pdm_chain_frontend.v"), encoding="utf-8") as fh:
            fe_src = fh.read()
        self.assertNotIn("i4_nxt", fe_src, "CIC integrators should be pipelined 1 adder per 96 MHz cycle")
        self.assertIn("comb_s4", fe_src, "CIC combs should be pipelined 1 subtractor per 96 MHz cycle")

    def test_uart_frame_tx_infers_sync_bsram(self):
        with open(os.path.join(_RTL_DIR, "uart_frame_tx.v"), encoding="utf-8") as fh:
            tx_src = fh.read()
        self.assertIn('(* ram_style = "block" *)', tx_src)
        self.assertNotIn("initial begin", tx_src, "Remove initial zeroing loop so Yosys/Gowin infer BSRAM")
        self.assertRegex(tx_src, r"always\s+@\(posedge\s+clk_96m\)\s+begin[\s\S]*?frame_mem\[mem_wr_addr\]\s*<=")
        self.assertRegex(tx_src, r"rd_pix_word\s*<=\s*frame_mem\[mem_rd_addr\]\s*;")

    def test_rtl_biquad_coeffs_match_golden_and_scipy(self):
        import pdm_chain_sim as S
        qsos = S.quantize_sos(S.design(("butter", 2)))
        expected = {
            "SEC0_B0": int(qsos[0, 0]),
            "SEC0_FB1": -int(qsos[0, 4]),
            "SEC0_FB2": -int(qsos[0, 5]),
            "SEC1_B0": int(qsos[1, 0]),
            "SEC1_FB1": -int(qsos[1, 4]),
            "SEC1_FB2": -int(qsos[1, 5]),
        }
        with open(os.path.join(_RTL_DIR, "pdm_chain_frontend.v"), encoding="utf-8") as fh:
            fe_src = fh.read()
        for name, val in expected.items():
            m = re.search(rf"parameter\s+signed\s+\[17:0\]\s+{name}\s*=\s*(-?)18'sd(\d+)", fe_src)
            self.assertIsNotNone(m, f"Missing RTL coefficient {name}")
            rtl_val = -int(m.group(2)) if m.group(1) == "-" else int(m.group(2))
            self.assertEqual(rtl_val, val, f"RTL {name}={rtl_val} != scipy Q3.14 {val}")

        with open(os.path.join(_DSP_DIR, "golden", "biquad_coeffs.txt"), encoding="utf-8") as fh:
            golden_txt = fh.read()
        self.assertIn(f"b0={expected['SEC0_B0']} b1={2*expected['SEC0_B0']} b2={expected['SEC0_B0']} fb1={expected['SEC0_FB1']} fb2={expected['SEC0_FB2']}", golden_txt)
        self.assertIn(f"b0={expected['SEC1_B0']} b1={-2*expected['SEC1_B0']} b2={expected['SEC1_B0']} fb1={expected['SEC1_FB1']} fb2={expected['SEC1_FB2']}", golden_txt)


if __name__ == "__main__":
    unittest.main()
