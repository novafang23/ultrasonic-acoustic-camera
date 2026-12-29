`timescale 1ns / 1ps

// 32 x 72-bit Dual-Port Distributed RAM for Biquad State Storage
// Supports synchronous warm-reset clear via clr_en/clr_addr (driven by frontend FSM)
// without putting an async reset on the memory array itself.
// Packed word: [71:54]=y2, [53:36]=y1, [35:18]=x2, [17:0]=x1
// Address: {sec_idx, ch_idx} -> 0..15 for section 0, 16..31 for section 1.
module biquad_state_ram #(
    parameter DEPTH = 32,
    parameter WIDTH = 72
)(
    input  wire             clk,
    input  wire             clr_en,
    input  wire [4:0]       clr_addr,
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

    wire             eff_we   = clr_en | we;
    wire [4:0]       eff_addr = clr_en ? clr_addr : addr_w;
    wire [WIDTH-1:0] eff_din  = clr_en ? {WIDTH{1'b0}} : din;

    always @(posedge clk) begin
        if (eff_we)
            mem[eff_addr] <= eff_din;
    end

    assign dout = mem[addr_r];

endmodule
