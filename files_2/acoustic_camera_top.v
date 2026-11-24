`timescale 1ns / 1ps

// Top-Level Ultrasonic Acoustic Camera FPGA Pipeline
// Connects 8-wire DDR PDM Array -> CIC+Compensator+Biquad -> 8x8 DAS Beamformer -> UART TX
module acoustic_camera_top #(
    parameter ENABLE_CIC_COMP = 1,
    parameter DWELL_LOG2      = 8,
    parameter WARMUP_SAMPLES  = 128,
    parameter POWER_SHIFT     = 10,
    parameter CLKS_PER_BIT    = 104,
    parameter DELAY_ROM_FILE  = "delay_rom.hex"
)(
    input  wire       clk_96m,
    input  wire       rst_n,
    output wire       pdm_clk_out,
    input  wire [7:0] pdm_data_in,
    output wire       uart_tx,
    output wire       frame_done_dbg
);

    wire        pdm_valid;
    wire [15:0] pdm_bits;

    wire               pcm_valid;
    wire [3:0]         pcm_ch_idx;
    wire signed [17:0] pcm_out;

    wire        pixel_valid;
    wire [5:0]  pixel_idx;
    wire [15:0] pixel_energy;
    wire        frame_done;
    wire [15:0] frame_id;

    pdm_rx u_pdm_rx (
        .clk_96m       (clk_96m),
        .rst_n         (rst_n),
        .pdm_clk_out   (pdm_clk_out),
        .pdm_data_in   (pdm_data_in),
        .pdm_valid_out (pdm_valid),
        .pdm_bits_out  (pdm_bits)
    );

    pdm_chain_frontend #(
        .NUM_MICS        (16),
        .ENABLE_CIC_COMP (ENABLE_CIC_COMP)
    ) u_frontend (
        .clk_96m      (clk_96m),
        .rst_n        (rst_n),
        .pdm_valid_in (pdm_valid),
        .pdm_bits_in  (pdm_bits),
        .cic_valid    (),
        .cic_ch0_dbg  (),
        .pcm_valid    (pcm_valid),
        .pcm_ch_idx   (pcm_ch_idx),
        .pcm_out      (pcm_out)
    );

    beamformer_grid #(
        .NUM_MICS       (16),
        .DELAY_BITS     (7),
        .DATA_WIDTH     (18),
        .DWELL_LOG2     (DWELL_LOG2),
        .WARMUP_SAMPLES (WARMUP_SAMPLES),
        .POWER_SHIFT    (POWER_SHIFT),
        .DELAY_ROM_FILE (DELAY_ROM_FILE)
    ) u_beamformer_grid (
        .clk_96m      (clk_96m),
        .rst_n        (rst_n),
        .pcm_valid    (pcm_valid),
        .pcm_ch_idx   (pcm_ch_idx),
        .pcm_out      (pcm_out),
        .pixel_valid  (pixel_valid),
        .pixel_idx    (pixel_idx),
        .pixel_energy (pixel_energy),
        .frame_done   (frame_done),
        .frame_id     (frame_id)
    );

    uart_frame_tx #(
        .CLKS_PER_BIT (CLKS_PER_BIT)
    ) u_uart_tx (
        .clk_96m      (clk_96m),
        .rst_n        (rst_n),
        .pixel_valid  (pixel_valid),
        .pixel_idx    (pixel_idx),
        .pixel_energy (pixel_energy),
        .frame_done   (frame_done),
        .frame_id     (frame_id),
        .uart_tx      (uart_tx),
        .tx_busy      ()
    );

    assign frame_done_dbg = frame_done;

endmodule
