`timescale 1ns / 1ps

// 64-Pixel (8x8) Ultrasonic Acoustic Camera Grid Scanner
// Sweeps steering vectors across an 8x8 FOV delay ROM and outputs scaled 16-bit energies.
module beamformer_grid #(
    parameter NUM_MICS       = 16,
    parameter DELAY_BITS     = 7,
    parameter DATA_WIDTH     = 18,
    parameter DWELL_LOG2     = 8,              // 256 samples/pixel -> ~27.3 ms/frame @ 600 kHz
    parameter WARMUP_SAMPLES = 128,            // Allow delay BRAM & filters to settle before pixel 0
    parameter POWER_SHIFT    = 10,
    parameter DELAY_ROM_FILE = "delay_rom.hex"
)(
    input  wire                        clk_96m,
    input  wire                        rst_n,
    input  wire                        pcm_valid,
    input  wire [3:0]                  pcm_ch_idx,
    input  wire signed [DATA_WIDTH-1:0] pcm_out,
    output reg                         pixel_valid,
    output reg  [5:0]                  pixel_idx,
    output reg  [15:0]                 pixel_energy,
    output reg                         frame_done,
    output reg  [15:0]                 frame_id
);

    reg [NUM_MICS*DELAY_BITS-1:0] delay_rom [0:63];
    initial begin
        $readmemh(DELAY_ROM_FILE, delay_rom);
    end

    reg [5:0]  cur_pixel;
    reg [15:0] cur_frame_id;
    reg [15:0] warmup_cnt;
    wire       warmed_up = (warmup_cnt >= WARMUP_SAMPLES);

    wire [NUM_MICS*DELAY_BITS-1:0] cur_steer_delays = delay_rom[cur_pixel];
    wire        bf_power_valid;
    wire [31:0] bf_power;

    das_beamformer #(
        .NUM_MICS   (NUM_MICS),
        .DELAY_BITS (DELAY_BITS),
        .DATA_WIDTH (DATA_WIDTH),
        .DWELL_LOG2 (DWELL_LOG2)
    ) u_das (
        .clk              (clk_96m),
        .rst_n            (rst_n),
        .pcm_valid        (pcm_valid),
        .pcm_ch_idx       (pcm_ch_idx),
        .pcm_out          (pcm_out),
        .steer_delays     (cur_steer_delays),
        .dwell_enable     (warmed_up),
        .beam_valid       (),
        .beam_sum         (),
        .beam_power_valid (bf_power_valid),
        .beam_power       (bf_power)
    );

    wire [31:0] shifted_power = bf_power >> POWER_SHIFT;
    wire [15:0] sat_energy    = (|shifted_power[31:16]) ? 16'hFFFF : shifted_power[15:0];

    always @(posedge clk_96m or negedge rst_n) begin
        if (!rst_n) begin
            cur_pixel    <= 6'd0;
            cur_frame_id <= 16'd0;
            warmup_cnt   <= 16'd0;
            pixel_valid  <= 1'b0;
            pixel_idx    <= 6'd0;
            pixel_energy <= 16'd0;
            frame_done   <= 1'b0;
            frame_id     <= 16'd0;
        end else begin
            pixel_valid <= 1'b0;
            frame_done  <= 1'b0;

            if (!warmed_up && pcm_valid && (pcm_ch_idx == 4'd15)) begin
                warmup_cnt <= warmup_cnt + 16'd1;
            end

            if (bf_power_valid) begin
                pixel_valid  <= 1'b1;
                pixel_idx    <= cur_pixel;
                pixel_energy <= sat_energy;

                if (cur_pixel == 6'd63) begin
                    frame_done   <= 1'b1;
                    frame_id     <= cur_frame_id;
                    cur_frame_id <= cur_frame_id + 16'd1;
                    cur_pixel    <= 6'd0;
                end else begin
                    cur_pixel    <= cur_pixel + 6'd1;
                end
            end
        end
    end

endmodule
