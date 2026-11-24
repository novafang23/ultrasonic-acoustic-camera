`timescale 1ns / 1ps

// 16-Channel Delay-and-Sum (DAS) Ultrasonic Acoustic Beamformer
// True Dual-Port Synchronous BRAM Sample Buffer (2048 x 18 bits)
// Supports full FOV up to +/-90 deg (128 samples delay per channel).
module das_beamformer #(
    parameter NUM_MICS   = 16,
    parameter DELAY_BITS = 7,     // 128 samples delay per channel (covers full +/-90 deg)
    parameter DATA_WIDTH = 18,
    parameter DWELL_LOG2 = 8      // 2^DWELL_LOG2 samples integrated per beam_power update
)(
    input  wire                           clk,
    input  wire                           rst_n,

    // Input PCM stream from frontend biquad (600 kHz sample rate)
    input  wire                           pcm_valid,
    input  wire [3:0]                     pcm_ch_idx,
    input  wire signed [DATA_WIDTH-1:0]   pcm_out,

    // Steering delay table for target angle (16 channels x 7-bit delay)
    input  wire [NUM_MICS*DELAY_BITS-1:0] steer_delays,
    input  wire                           dwell_enable,

    // Beamformed output
    output reg                            beam_valid,
    output reg  signed [21:0]             beam_sum,
    output reg                            beam_power_valid,
    output reg  [31:0]                    beam_power
);

    localparam POWER_ACC_WIDTH = 32 + DWELL_LOG2;

    // 2048 x 18 true synchronous block RAM (16 channels x 128 samples)
    (* ram_style = "block" *)
    reg signed [DATA_WIDTH-1:0] sample_ram [0:2047];

    integer init_i;
    initial begin
        for (init_i = 0; init_i < 2048; init_i = init_i + 1)
            sample_ram[init_i] = {DATA_WIDTH{1'b0}};
    end

    reg [DELAY_BITS-1:0]   wr_ptr;
    reg [DELAY_BITS-1:0]   wr_ptr_d;
    reg                    summing;
    reg [4:0]              rd_ch;
    reg [4:0]              pipe_cnt;
    reg signed [21:0]      acc_sum;
    reg [POWER_ACC_WIDTH-1:0] acc_power;
    reg [DWELL_LOG2-1:0]   frame_cnt;

    // Buffer write logic
    wire [10:0] wr_addr = {pcm_ch_idx, wr_ptr};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr   <= {DELAY_BITS{1'b0}};
            wr_ptr_d <= {DELAY_BITS{1'b0}};
        end else if (pcm_valid) begin
            sample_ram[wr_addr] <= pcm_out;
            if (pcm_ch_idx == 4'd15) begin
                wr_ptr_d <= wr_ptr;
                wr_ptr   <= wr_ptr + 1'b1;
            end
        end
    end

    // Trigger summation when all 16 channels for current sample arrive
    wire start_sum = pcm_valid && (pcm_ch_idx == 4'd15);

    // Synchronous BRAM Read Pipeline
    wire [DELAY_BITS-1:0] curr_delay    = steer_delays[rd_ch[3:0]*DELAY_BITS +: DELAY_BITS];
    wire [DELAY_BITS-1:0] rd_sample_ptr = wr_ptr_d - curr_delay;
    wire [10:0]           rd_addr       = {rd_ch[3:0], rd_sample_ptr};

    reg signed [DATA_WIDTH-1:0] ram_rdata;
    always @(posedge clk) begin
        ram_rdata <= sample_ram[rd_addr]; // Synchronous clocked read (true BRAM)
    end

    // Power integration on latched 16-channel beam_sum (includes Ch 15 and final dwell sample)
    wire signed [15:0] beam_sum_trunc = beam_sum[21:6];
    wire signed [31:0] sq_signed      = beam_sum_trunc * beam_sum_trunc;
    wire [POWER_ACC_WIDTH-1:0] next_acc_power =
        acc_power + {{(POWER_ACC_WIDTH-32){1'b0}}, sq_signed};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            summing          <= 1'b0;
            rd_ch            <= 5'd0;
            pipe_cnt         <= 5'd0;
            acc_sum          <= 22'sd0;
            beam_valid       <= 1'b0;
            beam_sum         <= 22'sd0;
            acc_power        <= {POWER_ACC_WIDTH{1'b0}};
            beam_power       <= 32'd0;
            beam_power_valid <= 1'b0;
            frame_cnt        <= {DWELL_LOG2{1'b0}};
        end else begin
            beam_valid       <= 1'b0;
            beam_power_valid <= 1'b0;

            if (start_sum) begin
                summing  <= 1'b1;
                rd_ch    <= 5'd0;
                pipe_cnt <= 5'd0;
                acc_sum  <= 22'sd0;
            end else if (summing) begin
                pipe_cnt <= pipe_cnt + 5'd1;
                if (rd_ch < 5'd15)
                    rd_ch <= rd_ch + 5'd1;

                if (pipe_cnt >= 5'd1 && pipe_cnt <= 5'd15) begin
                    acc_sum <= acc_sum + ram_rdata;
                end

                if (pipe_cnt == 5'd16) begin
                    summing    <= 1'b0;
                    beam_valid <= 1'b1;
                    beam_sum   <= acc_sum + ram_rdata;
                end
            end

            if (!dwell_enable) begin
                acc_power <= {POWER_ACC_WIDTH{1'b0}};
                frame_cnt <= {DWELL_LOG2{1'b0}};
            end else if (beam_valid) begin
                if (frame_cnt == {DWELL_LOG2{1'b1}}) begin
                    beam_power       <= next_acc_power[DWELL_LOG2 +: 32];
                    beam_power_valid <= 1'b1;
                    acc_power        <= {POWER_ACC_WIDTH{1'b0}};
                    frame_cnt        <= {DWELL_LOG2{1'b0}};
                end else begin
                    acc_power <= next_acc_power;
                    frame_cnt <= frame_cnt + 1'b1;
                end
            end
        end
    end

endmodule
