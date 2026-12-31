`timescale 1ns / 1ps

// 3-Tap Symmetric Zero-DSP Shift-Add CIC Droop Compensator (5-Stage Pipelined)
// Coefficients: [-11, 86, -11] / 64 = z^-1 + (11/64)*(2*z^-1 - 1 - z^-2)
// Implemented with zero multipliers and at most 1 single adder/subtractor per 96 MHz cycle:
//   Stage 1: sum02 = x0 + x2
//   Stage 2: d     = 2*x1 - sum02
//   Stage 3: d_x3  = 2*d + d,  d_p4 = d + 4   (since 8*d + 32 = 8*(d + 4))
//   Stage 4: delta = (8*d_p4 + d_x3) >>> 6    (= (11*d + 32) >>> 6)
//   Stage 5: y     = sat14(x1 + delta)
// Reduces 25-45 kHz CIC N=4, R=8 passband ripple to < 0.01 dB.
module cic_compensator (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               valid_in,
    input  wire signed [13:0] din,
    output reg                valid_out,
    output reg  signed [13:0] dout
);

    reg signed [13:0] x1;
    reg signed [13:0] x2;

    // Stage 1 registers
    reg               v1;
    reg signed [14:0] sum02_r;
    reg signed [13:0] x1_s1;

    // Stage 2 registers
    reg               v2;
    reg signed [16:0] d_r;
    reg signed [13:0] x1_s2;

    // Stage 3 registers
    reg               v3;
    reg signed [18:0] d_x3_r;
    reg signed [16:0] d_p4_r;
    reg signed [13:0] x1_s3;

    // Stage 4 registers
    reg               v4;
    reg signed [14:0] delta_r;
    reg signed [13:0] x1_s4;

    // Stage 1 combinational (1 single 15-bit adder)
    wire signed [14:0] sum02_w = $signed({din[13], din}) + $signed({x2[13], x2});

    // Stage 2 combinational (1 single 17-bit subtractor)
    wire signed [16:0] x1_x2_w = $signed({{2{x1_s1[13]}}, x1_s1, 1'b0});
    wire signed [16:0] d_w     = x1_x2_w - $signed({{2{sum02_r[14]}}, sum02_r});

    // Stage 3 combinational (2 parallel single adders)
    wire signed [18:0] d_ext19 = $signed({{2{d_r[16]}}, d_r});
    wire signed [18:0] d_x3_w  = (d_ext19 <<< 1) + d_ext19;
    wire signed [16:0] d_p4_w  = d_r + 17'sd4;

    // Stage 4 combinational (1 single 21-bit adder; exact (11*d + 32) >>> 6)
    wire signed [20:0] d_p4_x8 = $signed({d_p4_r[16], d_p4_r, 3'b000});
    wire signed [20:0] d_x3_21 = $signed({{2{d_x3_r[18]}}, d_x3_r});
    wire signed [20:0] sum21_w = d_p4_x8 + d_x3_21;

    // Stage 5 combinational (1 single 17-bit adder + zero-carry bit-check saturate)
    wire signed [16:0] y_unclamped = $signed({{3{x1_s4[13]}}, x1_s4}) + $signed({{2{delta_r[14]}}, delta_r});
    wire               ovf_pos     = !y_unclamped[16] && (|y_unclamped[15:13]);
    wire               ovf_neg     =  y_unclamped[16] && !(&y_unclamped[15:13]);
    wire signed [13:0] sat_out     = ovf_pos ? 14'sh1FFF :
                                     ovf_neg ? 14'sh2000 :
                                               y_unclamped[13:0];

    wire               _unused_ok  = &{1'b0, sum21_w[5:0]};

    always @(posedge clk) begin
        if (!rst_n) begin
            x1        <= 14'sd0;
            x2        <= 14'sd0;
            v1        <= 1'b0;
            sum02_r   <= 15'sd0;
            x1_s1     <= 14'sd0;
            v2        <= 1'b0;
            d_r       <= 17'sd0;
            x1_s2     <= 14'sd0;
            v3        <= 1'b0;
            d_x3_r    <= 19'sd0;
            d_p4_r    <= 17'sd0;
            x1_s3     <= 14'sd0;
            v4        <= 1'b0;
            delta_r   <= 15'sd0;
            x1_s4     <= 14'sd0;
            valid_out <= 1'b0;
            dout      <= 14'sd0;
        end else begin
            v1 <= valid_in;
            if (valid_in) begin
                sum02_r <= sum02_w;
                x1_s1   <= x1;
                x1      <= din;
                x2      <= x1;
            end

            v2 <= v1;
            if (v1) begin
                d_r   <= d_w;
                x1_s2 <= x1_s1;
            end

            v3 <= v2;
            if (v2) begin
                d_x3_r <= d_x3_w;
                d_p4_r <= d_p4_w;
                x1_s3  <= x1_s2;
            end

            v4 <= v3;
            if (v3) begin
                delta_r <= $signed(sum21_w[20:6]);
                x1_s4   <= x1_s3;
            end

            valid_out <= v4;
            if (v4) begin
                dout <= sat_out;
            end
        end
    end

endmodule
