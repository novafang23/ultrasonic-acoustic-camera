`timescale 1ns / 1ps

// 16-Channel Delay-and-Sum (DAS) Ultrasonic Acoustic Beamformer
// Buffers incoming 18-bit PCM samples into a circular memory buffer and
// steers the acoustic focus according to specified per-channel sample delays.
module das_beamformer #(
    parameter NUM_MICS   = 16,
    parameter DELAY_BITS = 6,     // Up to 64 samples delay
    parameter DATA_WIDTH = 18
)(
    input  wire                    clk,
    input  wire                    rst_n,
    
    // Input PCM stream from frontend biquad (600 kHz sample rate)
    input  wire                    pcm_valid,
    input  wire [3:0]              pcm_ch_idx,
    input  wire signed [DATA_WIDTH-1:0] pcm_out,

    // Steering delay table for target angle (16 channels x 6-bit delay)
    input  wire [NUM_MICS*DELAY_BITS-1:0] steer_delays,

    // Beamformed output
    output reg                     beam_valid,
    output reg  signed [21:0]      beam_sum,
    output reg  [31:0]             beam_power
);

    // 1024 x 18 dual-port circular sample buffer (16 channels x 64 samples)
    (* ram_style = "block" *)
    reg signed [DATA_WIDTH-1:0] sample_ram [0:1023];

    reg [DELAY_BITS-1:0] wr_ptr;
    reg [DELAY_BITS-1:0] wr_ptr_d;
    reg [4:0]            sum_cnt;
    reg                  summing;
    reg signed [21:0]    acc_sum;
    reg [31:0]           acc_power;
    reg [7:0]            frame_cnt;

    // Buffer write logic
    wire [9:0] wr_addr = {pcm_ch_idx, wr_ptr};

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

    // Trigger summation when all 16 channels for current sample are received
    wire start_sum = pcm_valid && (pcm_ch_idx == 4'd15);

    // Unpack delay for current summing channel
    wire [DELAY_BITS-1:0] curr_delay;
    assign curr_delay = steer_delays[sum_cnt[3:0]*DELAY_BITS +: DELAY_BITS];

    wire [DELAY_BITS-1:0] rd_sample_ptr = wr_ptr_d - curr_delay;
    wire [9:0] rd_addr = {sum_cnt[3:0], rd_sample_ptr};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            summing    <= 1'b0;
            sum_cnt    <= 5'd0;
            acc_sum    <= 22'sd0;
            beam_valid <= 1'b0;
            beam_sum   <= 22'sd0;
            acc_power  <= 32'd0;
            beam_power <= 32'd0;
            frame_cnt  <= 8'd0;
        end else begin
            beam_valid <= 1'b0;

            if (start_sum) begin
                summing <= 1'b1;
                sum_cnt <= 5'd0;
                acc_sum <= 22'sd0;
            end else if (summing) begin
                if (sum_cnt < 5'd16) begin
                    acc_sum <= acc_sum + sample_ram[rd_addr];
                    sum_cnt <= sum_cnt + 5'd1;
                end else begin
                    summing    <= 1'b0;
                    beam_valid <= 1'b1;
                    beam_sum   <= acc_sum;

                    // Power accumulation (scaled energy detector)
                    // Take upper bits of square to fit 32-bit register
                    acc_power <= acc_power + (acc_sum[21:6] * acc_sum[21:6]);
                    frame_cnt <= frame_cnt + 8'd1;

                    if (frame_cnt == 8'd255) begin
                        beam_power <= acc_power;
                        acc_power  <= 32'd0;
                        frame_cnt  <= 8'd0;
                    end
                end
            end
        end
    end

endmodule
