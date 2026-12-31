`timescale 1ns / 1ps

// Bit-Exact Testbench for rtl/pdm_chain_frontend.v (CIC -> Optional Comp -> 1-DSP TDM Biquad)
module tb_frontend;
    parameter ENABLE_CIC_COMP = 0;
    parameter NB = 4000;
    localparam NS = NB / 8;

    reg clk = 1'b0;
    always #5.2083 clk = ~clk; // 96.0 MHz

    reg rst_n = 1'b0;
    reg pdm_valid_in = 1'b0;
    reg [15:0] pdm_bits_in = 16'd0;

    wire cic_valid;
    wire signed [13:0] cic_ch0_dbg;
    wire pcm_valid;
    wire [3:0] pcm_ch_idx;
    wire signed [17:0] pcm_out;

    pdm_chain_frontend #(
        .NUM_MICS        (16),
        .ENABLE_CIC_COMP (ENABLE_CIC_COMP)
    ) dut (
        .clk_96m      (clk),
        .rst_n        (rst_n),
        .pdm_valid_in (pdm_valid_in),
        .pdm_bits_in  (pdm_bits_in),
        .cic_valid    (cic_valid),
        .cic_ch0_dbg  (cic_ch0_dbg),
        .pcm_valid    (pcm_valid),
        .pcm_ch_idx   (pcm_ch_idx),
        .pcm_out      (pcm_out)
    );

    reg [15:0] bits_mem [0:NB-1];
    reg [13:0] exp_cic  [0:NS-1];
    reg [17:0] exp_pcm  [0:NS*16-1];

    integer cic_n = 0, cic_err = 0, pcm_err = 0, pcm_tot = 0, i, k;
    integer ch_n [0:15];

    initial begin
        $readmemh("pdm16.hex", bits_mem);
        $readmemh("exp_cic0.hex", exp_cic);
        $readmemh("exp_pcm.hex", exp_pcm);
        for (i = 0; i < 16; i = i + 1) ch_n[i] = 0;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        // Wait for 32-cycle warm-reset RAM clear FSM to complete
        repeat (40) @(posedge clk);

        for (k = 0; k < NB; k = k + 1) begin
            @(posedge clk); #1;
            pdm_valid_in = 1'b1;
            pdm_bits_in  = bits_mem[k];
            @(posedge clk); #1;
            pdm_valid_in = 1'b0;
            repeat (18) @(posedge clk);
        end
        repeat (400) @(posedge clk);

        $display("CIC  ch0: %0d samples checked, %0d mismatches", cic_n, cic_err);
        $display("PCM all : %0d samples checked, %0d mismatches", pcm_tot, pcm_err);
        if (cic_err == 0 && pcm_err == 0 && pcm_tot == NS * 16)
            $display("RESULT: PASS (bit-exact)");
        else
            $display("RESULT: FAIL");
        $finish;
    end

    always @(posedge clk) if (cic_valid) begin
        if (cic_n < NS) begin
            if ((^cic_ch0_dbg === 1'bx) || (^exp_cic[cic_n] === 1'bx) || (cic_ch0_dbg !== exp_cic[cic_n])) begin
                cic_err = cic_err + 1;
                if (cic_err <= 3)
                    $display("CIC mismatch k=%0d got=%h exp=%h", cic_n, cic_ch0_dbg, exp_cic[cic_n]);
            end
        end
        cic_n = cic_n + 1;
    end

    always @(posedge clk) if (pcm_valid) begin
        if (ch_n[pcm_ch_idx] < NS) begin
            pcm_tot = pcm_tot + 1;
            if ((^pcm_out === 1'bx) || (^exp_pcm[ch_n[pcm_ch_idx]*16 + pcm_ch_idx] === 1'bx) ||
                (pcm_out !== exp_pcm[ch_n[pcm_ch_idx]*16 + pcm_ch_idx])) begin
                pcm_err = pcm_err + 1;
                if (pcm_err <= 5)
                    $display("PCM mismatch ch=%0d k=%0d got=%h exp=%h",
                        pcm_ch_idx, ch_n[pcm_ch_idx], pcm_out, exp_pcm[ch_n[pcm_ch_idx]*16 + pcm_ch_idx]);
            end
        end
        ch_n[pcm_ch_idx] = ch_n[pcm_ch_idx] + 1;
    end
endmodule
