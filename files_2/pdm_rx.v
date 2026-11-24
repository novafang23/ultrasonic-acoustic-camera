`timescale 1ns / 1ps

// 8-Wire Dual-Data-Rate (DDR) PDM Microphone Array Receiver
// Generates 4.8 MHz PDM_CLK from 96.0 MHz system clock (divide by 20).
// Each data wire carries 2 microphones:
//   - Even mic (2*i, SELECT=GND): sampled during PDM_CLK HIGH phase
//   - Odd  mic (2*i+1, SELECT=VDD): sampled during PDM_CLK LOW phase
module pdm_rx (
    input  wire        clk_96m,
    input  wire        rst_n,
    output reg         pdm_clk_out,
    input  wire [7:0]  pdm_data_in,
    output reg         pdm_valid_out,
    output reg  [15:0] pdm_bits_out
);

    reg [4:0] clk_div;
    reg [7:0] data_sync1, data_sync2;
    reg [7:0] even_bits;

    integer i;
    reg [15:0] interleaved;
    always @(*) begin
        for (i = 0; i < 8; i = i + 1) begin
            interleaved[2*i]     = even_bits[i];
            interleaved[2*i + 1] = data_sync2[i];
        end
    end

    always @(posedge clk_96m or negedge rst_n) begin
        if (!rst_n) begin
            clk_div       <= 5'd0;
            pdm_clk_out   <= 1'b0;
            data_sync1    <= 8'd0;
            data_sync2    <= 8'd0;
            even_bits     <= 8'd0;
            pdm_valid_out <= 1'b0;
            pdm_bits_out  <= 16'd0;
        end else begin
            // 2-FF input synchronizer
            data_sync1 <= pdm_data_in;
            data_sync2 <= data_sync1;

            pdm_valid_out <= 1'b0;
            pdm_clk_out   <= (clk_div < 5'd10);

            if (clk_div == 5'd9) begin
                even_bits <= data_sync2;
            end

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
