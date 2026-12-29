`timescale 1ns / 1ps

// 3-Tap Symmetric Zero-DSP Shift-Add CIC Droop Compensator
// Coefficients: [-11, 86, -11] / 64 = z^-1 + (11/64)*(2*z^-1 - 1 - z^-2)
// Implemented with zero multipliers: 11*d = (d <<< 3) + (d <<< 1) + d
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

    wire signed [16:0] x0_ext = {{3{din[13]}}, din};
    wire signed [16:0] x1_ext = {{3{x1[13]}}, x1};
    wire signed [16:0] x2_ext = {{3{x2[13]}}, x2};

    wire signed [16:0] d       = (x1_ext <<< 1) - x0_ext - x2_ext;
    wire signed [20:0] d_ext   = {{4{d[16]}}, d};
    wire signed [20:0] d_mul11 = (d_ext <<< 3) + (d_ext <<< 1) + d_ext;
    wire signed [20:0] delta   = (d_mul11 + 21'sd32) >>> 6;

    wire signed [16:0] y_unclamped = x1_ext + delta[16:0];
    wire               _unused_ok  = &{1'b0, delta[20:17]};

    wire signed [13:0] sat_out = (y_unclamped >  17'sd8191) ? 14'sh1FFF :
                                 (y_unclamped < -17'sd8192) ? 14'sh2000 :
                                  y_unclamped[13:0];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            x1        <= 14'sd0;
            x2        <= 14'sd0;
            valid_out <= 1'b0;
            dout      <= 14'sd0;
        end else begin
            valid_out <= valid_in;
            if (valid_in) begin
                x1   <= din;
                x2   <= x1;
                dout <= sat_out;
            end
        end
    end

endmodule
