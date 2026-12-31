`timescale 1ns / 1ps

// 8-Wire Dual-Data-Rate (DDR) PDM Microphone Array Receiver
// Generates 4.8 MHz PDM_CLK from 96.0 MHz clk_96m (divide by 20).
// Each wire carries two microphones:
//   - SELECT=GND (even mics 2*i)   -> Knowles SPH0641LU4H-1 drives on FALLING edge (LOW phase)
//   - SELECT=VDD (odd mics 2*i+1)  -> Knowles SPH0641LU4H-1 drives on RISING edge  (HIGH phase)
// SWAP_LR=1 (default) maps LOW phase -> even channels and HIGH phase -> odd channels to match
// the Knowles datasheet; XOR'd with live swap_lr_en to allow runtime flipping without resynth.
// SAMPLE_TAP (0..14) tunes sampling phase with modulo-20 wraparound so late-phase sampling
// (e.g., 11..12 -> 93.8..104.2 ns after clock launch, ~79..89 ns net mic t_DV budget) is
// selectable during bring-up.
module pdm_rx #(
    parameter SWAP_LR    = 1,
    parameter SAMPLE_TAP = 11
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
    localparam [4:0] TAP_LOW  = (SAMPLE_TAP >= 10) ? (SAMPLE_TAP[4:0] - 5'd10)
                                                   : (SAMPLE_TAP[4:0] + 5'd10);

    reg [4:0] clk_div;
    (* ASYNC_REG = "TRUE" *) reg [7:0] data_sync1;
    (* ASYNC_REG = "TRUE" *) reg [7:0] data_sync2;
    reg [7:0] first_bits;
    reg       have_first;

    wire swap_eff = SWAP_LR[0] ^ swap_lr_en;

    integer i;
    reg [15:0] interleaved;
    always @(*) begin
        interleaved = 16'd0;
        for (i = 0; i < 8; i = i + 1) begin
            if (swap_eff) begin
                interleaved[2*i]     = data_sync2[i];
                interleaved[2*i + 1] = first_bits[i];
            end else begin
                interleaved[2*i]     = first_bits[i];
                interleaved[2*i + 1] = data_sync2[i];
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
            have_first    <= 1'b0;
            pdm_valid_out <= 1'b0;
            pdm_bits_out  <= 16'd0;
        end else begin
            data_sync1 <= pdm_data_in;
            data_sync2 <= data_sync1;

            pdm_valid_out <= 1'b0;
            pdm_clk_out   <= (clk_div < 5'd10);

            if (clk_div == TAP_HIGH) begin
                first_bits <= data_sync2;
                have_first <= 1'b1;
            end

            if (clk_div == TAP_LOW && have_first) begin
                pdm_bits_out  <= interleaved;
                pdm_valid_out <= 1'b1;
            end

            if (clk_div == 5'd19)
                clk_div <= 5'd0;
            else
                clk_div <= clk_div + 5'd1;
        end
    end

endmodule
