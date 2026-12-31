`timescale 1ns / 1ps

// Gowin GW2AR-18 rPLL Wrapper for Sipeed Tang Nano 20K
// Converts onboard 27.000 MHz crystal -> exact 96.000 MHz clk_96m:
//   PFD    = 27.0 / (IDIV_SEL + 1)  = 27.0 / 9  = 3.000 MHz (range: 3..400 MHz)
//   CLKOUT = PFD  * (FBDIV_SEL + 1) =  3.0 * 32 = 96.000 MHz
//   VCO    = CLKOUT * ODIV_SEL      = 96.0 * 8  = 768.000 MHz (range: 600..1200 MHz)
module tang_nano_20k_pll (
    input  wire clk_27m,
    output wire clk_96m,
    output wire pll_lock
);

`ifdef SIMULATION
    wire _unused_ok = &{1'b0, clk_27m};
    reg clk_sim;
    reg [3:0] lock_cnt;
    initial begin
        clk_sim  = 1'b0;
        lock_cnt = 4'd0;
    end
    always #5.2083 clk_sim = ~clk_sim;
    always @(posedge clk_sim) begin
        if (lock_cnt < 4'd10)
            lock_cnt <= lock_cnt + 4'd1;
    end
    assign clk_96m  = clk_sim;
    assign pll_lock = (lock_cnt == 4'd10);
`else
    wire clkoutp_nc;
    wire clkoutd_nc;
    wire clkoutd3_nc;
    wire _unused_pll_ok = &{1'b0, clkoutp_nc, clkoutd_nc, clkoutd3_nc};

    rPLL #(
        .FCLKIN           ("27"),
        .DYN_IDIV_SEL     ("false"),
        .IDIV_SEL         (8),        // /9  -> PFD = 3.0 MHz
        .DYN_FBDIV_SEL    ("false"),
        .FBDIV_SEL        (31),       // x32 -> CLKOUT = 96.0 MHz
        .DYN_ODIV_SEL     ("false"),
        .ODIV_SEL         (8),        // VCO = 768.0 MHz
        .PSDA_SEL         ("0000"),
        .DYN_DA_EN        ("false"),
        .DUTYDA_SEL       ("1000"),
        .CLKOUT_FT_DIR    (1'b1),
        .CLKOUTP_FT_DIR   (1'b1),
        .CLKOUT_DLY_STEP  (0),
        .CLKOUTP_DLY_STEP (0),
        .CLKFB_SEL        ("internal"),
        .CLKOUT_BYPASS    ("false"),
        .CLKOUTP_BYPASS   ("false"),
        .CLKOUTD_BYPASS   ("false"),
        .DYN_SDIV_SEL     (2),
        .CLKOUTD_SRC      ("CLKOUT"),
        .CLKOUTD3_SRC     ("CLKOUT"),
        .DEVICE           ("GW2AR-18C")
    ) u_rpll (
        .CLKOUT   (clk_96m),
        .LOCK     (pll_lock),
        .CLKOUTP  (clkoutp_nc),
        .CLKOUTD  (clkoutd_nc),
        .CLKOUTD3 (clkoutd3_nc),
        .RESET    (1'b0),
        .RESET_P  (1'b0),
        .CLKIN    (clk_27m),
        .CLKFB    (1'b0),
        .FBDSEL   (6'd0),
        .IDSEL    (6'd0),
        .ODSEL    (6'd0),
        .PSDA     (4'd0),
        .DUTYDA   (4'd0),
        .FDLY     (4'd0)
    );
`endif

endmodule
