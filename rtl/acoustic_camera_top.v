`timescale 1ns / 1ps

// Top-Level Ultrasonic Acoustic Camera FPGA Pipeline (Board-Agnostic Core)
// 8-wire DDR PDM -> (optional BIST mux) -> CIC+Comp+Biquad -> Snapshot 11x11 DAS -> CRC-16 UART TX
module acoustic_camera_top #(
    parameter ENABLE_CIC_COMP = 1,
    parameter SWAP_LR         = 1,
    parameter SAMPLE_TAP      = 11,
    parameter INTEGRATE_LOG2  = 7,
    parameter WARMUP_SAMPLES  = 128,
    parameter CLKS_PER_BIT    = 104,
    parameter DELAY_ROM_FILE  = "delay_rom.hex"
)(
    input  wire        clk_96m,
    input  wire        rst_n,
    input  wire        swap_lr_en,
    input  wire        bist_en,
    output wire        pdm_clk_out,
    input  wire [7:0]  pdm_data_in,
    output wire        uart_tx,
    output wire        tx_busy_dbg,
    output wire        frame_done_dbg,
    output wire [15:0] peak_energy_dbg
);

    wire        pdm_valid;
    wire [15:0] pdm_bits_rx;
    wire [15:0] pdm_bits_bist;
    wire [15:0] pdm_bits_mux = bist_en ? pdm_bits_bist : pdm_bits_rx;

    wire               pcm_valid;
    wire [3:0]         pcm_ch_idx;
    wire signed [17:0] pcm_out;

    wire        pixel_valid;
    wire [6:0]  pixel_idx;
    wire [15:0] pixel_energy;
    wire        frame_done;
    wire [15:0] frame_id;
    wire [15:0] peak_energy;

    wire [7:0] flags_byte = {5'b00000, bist_en, swap_lr_en, (ENABLE_CIC_COMP != 0)};

    pdm_rx #(
        .SWAP_LR    (SWAP_LR),
        .SAMPLE_TAP (SAMPLE_TAP)
    ) u_pdm_rx (
        .clk_96m       (clk_96m),
        .rst_n         (rst_n),
        .swap_lr_en    (swap_lr_en),
        .pdm_clk_out   (pdm_clk_out),
        .pdm_data_in   (pdm_data_in),
        .pdm_valid_out (pdm_valid),
        .pdm_bits_out  (pdm_bits_rx)
    );

    synth_pdm_bist u_bist (
        .clk_96m       (clk_96m),
        .rst_n         (rst_n),
        .enable        (bist_en),
        .pdm_tick      (pdm_valid),
        .bist_pdm_bits (pdm_bits_bist)
    );

    wire               cic_valid_nc;
    wire signed [13:0] cic_ch0_dbg_nc;
    wire               _unused_ok = &{1'b0, cic_valid_nc, cic_ch0_dbg_nc};

    pdm_chain_frontend #(
        .NUM_MICS        (16),
        .ENABLE_CIC_COMP (ENABLE_CIC_COMP)
    ) u_frontend (
        .clk_96m      (clk_96m),
        .rst_n        (rst_n),
        .pdm_valid_in (pdm_valid),
        .pdm_bits_in  (pdm_bits_mux),
        .cic_valid    (cic_valid_nc),
        .cic_ch0_dbg  (cic_ch0_dbg_nc),
        .pcm_valid    (pcm_valid),
        .pcm_ch_idx   (pcm_ch_idx),
        .pcm_out      (pcm_out)
    );

    snapshot_beamformer #(
        .NUM_MICS       (16),
        .NUM_PIXELS     (121),
        .DELAY_BITS     (7),
        .DATA_WIDTH     (18),
        .MAX_DELAY      (64),
        .INTEGRATE_LOG2 (INTEGRATE_LOG2),
        .WARMUP_SAMPLES (WARMUP_SAMPLES),
        .DELAY_ROM_FILE (DELAY_ROM_FILE)
    ) u_beamformer (
        .clk_96m         (clk_96m),
        .rst_n           (rst_n),
        .pcm_valid       (pcm_valid),
        .pcm_ch_idx      (pcm_ch_idx),
        .pcm_out         (pcm_out),
        .pixel_valid     (pixel_valid),
        .pixel_idx       (pixel_idx),
        .pixel_energy    (pixel_energy),
        .frame_done      (frame_done),
        .frame_id        (frame_id),
        .peak_energy_out (peak_energy)
    );

    uart_frame_tx #(
        .NUM_PIXELS   (121),
        .CLKS_PER_BIT (CLKS_PER_BIT)
    ) u_uart_tx (
        .clk_96m      (clk_96m),
        .rst_n        (rst_n),
        .pixel_valid  (pixel_valid),
        .pixel_idx    (pixel_idx),
        .pixel_energy (pixel_energy),
        .frame_done   (frame_done),
        .frame_id     (frame_id),
        .flags_byte   (flags_byte),
        .uart_tx      (uart_tx),
        .tx_busy      (tx_busy_dbg)
    );

    assign frame_done_dbg  = frame_done;
    assign peak_energy_dbg = peak_energy;

endmodule
