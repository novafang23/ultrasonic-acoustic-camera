`timescale 1ns / 1ps

// 32 x 72-bit Dual-Port Distributed RAM for Biquad State Storage
// Replaces 2,304 flip-flops from shift-register rings with compact LUT-RAM.
// Packed word per channel: [71:54]=y2, [53:36]=y1, [35:18]=x2, [17:0]=x1
// Address: {sec_idx, ch_idx} -> 0..15 for section 0, 16..31 for section 1.
module biquad_state_ram #(
    parameter DEPTH = 32,
    parameter WIDTH = 72
)(
    input  wire             clk,
    input  wire             we,
    input  wire [4:0]       addr_r,
    input  wire [4:0]       addr_w,
    input  wire [WIDTH-1:0] din,
    output wire [WIDTH-1:0] dout
);

    (* ram_style = "distributed" *)
    reg [WIDTH-1:0] mem [0:DEPTH-1];

    integer i;
    initial begin
        for (i = 0; i < DEPTH; i = i + 1)
            mem[i] = {WIDTH{1'b0}};
    end

    always @(posedge clk) begin
        if (we)
            mem[addr_w] <= din;
    end

    assign dout = mem[addr_r];

endmodule
