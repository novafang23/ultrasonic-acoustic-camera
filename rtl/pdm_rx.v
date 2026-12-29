`timescale 1ns / 1ps

// 8-Wire Dual-Data-Rate (DDR) PDM Microphone Array Receiver
// Generates 4.8 MHz PDM_CLK from 96.0 MHz clk_96m (divide by 20).
// Each wire carries two microphones:
//   - SELECT=GND (even mics 2*i)   and SELECT=VDD (odd mics 2*i+1)
// SWAP_LR parameter XOR'd with live swap_lr_en allows flipping L/R edge polarity
// at runtime without resynthesizing. SAMPLE_TAP (0..9) tunes sampling phase.
module pdm_rx #(
    parameter SWAP_LR    = 0,
    parameter SAMPLE_TAP = 9
)(
    input  wire        clk_96m,
    input  wire        rst_n,
    input  wire        swap_lr_en,
    output reg         pdm_clk_out,
    input  wire [7:0]  pdm_data_in,
    output reg         pdm_valid_out,
    output reg  [15:0] pdm_bits_out
);

    localparam [4:0] TAP_HIGH = SAMPLE_TAP[4:0];
    localparam [4:0] TAP_LOW  = SAMPLE_TAP[4:0] + 5'd10;

    reg [4:0] clk_div;
    (* ASYNC_REG = "TRUE" *) reg [7:0] data_sync1;
    (* ASYNC_REG = "TRUE" *) reg [7:0] data_sync2;
    reg [7:0] first_bits;
    reg [7:0] second_bits;

    wire       swap_eff = SWAP_LR[0] ^ swap_lr_en;
    wire [7:0] low_phase_bits = (SAMPLE_TAP == 9) ? data_sync2 : second_bits;

    integer i;
    reg [15:0] interleaved;
    always @(*) begin
        interleaved = 16'd0;
        for (i = 0; i < 8; i = i + 1) begin
            if (swap_eff) begin
                interleaved[2*i]     = low_phase_bits[i];
                interleaved[2*i + 1] = first_bits[i];
            end else begin
                interleaved[2*i]     = first_bits[i];
                interleaved[2*i + 1] = low_phase_bits[i];
            end
        end
    end

    always @(posedge clk_96m or negedge rst_n) begin
        if (!rst_n) begin
            clk_div       <= 5'd0;
            pdm_clk_out   <= 1'b0;
            data_sync1    <= 8'd0;
            data_sync2    <= 8'd0;
            first_bits    <= 8'd0;
            second_bits   <= 8'd0;
            pdm_valid_out <= 1'b0;
            pdm_bits_out  <= 16'd0;
        end else begin
            data_sync1 <= pdm_data_in;
            data_sync2 <= data_sync1;

            pdm_valid_out <= 1'b0;
            pdm_clk_out   <= (clk_div < 5'd10);

            if (clk_div == TAP_HIGH)
                first_bits <= data_sync2;

            if (clk_div == TAP_LOW)
                second_bits <= data_sync2;

            if (clk_div == 5'd19) begin
                clk_div       <= 5'd0;
                pdm_bits_out  <= interleaved;
                pdm_valid_out <= 1'b1;
            end else begin
                clk_div <= clk_div + 5'd1;
            end
        end
    end

endmodule
