`timescale 1ns / 1ps

// Zero-Rolling-Shutter Snapshot 11x11 Delay-and-Sum Beamformer + Mitchell Log2 Encoder
//
// Operation:
//   1. ST_WARMUP  : Waits WARMUP_SAMPLES decimated 16-ch samples for CIC/biquad settle.
//   2. ST_CAPTURE : Writes (MAX_DELAY + 2^INTEGRATE_LOG2) simultaneous 16-ch samples into
//                   a single 4096x18 synchronous BSRAM (4x 18Kb BSRAM on GW2AR-18).
//   3. ST_COMPUTE : Freezes sample_ram and evaluates ALL NUM_PIXELS (121) steering directions
//                   against the EXACT SAME time window (eliminates rolling-shutter smear!).
//   4. Pipeline   : beam_sum[21:4] (18-bit signed) -> 18x18 MULT -> 44-bit acc ->
//                   2-stage Mitchell log2 encoder (>108 dB dynamic range; 0.0042 dB worst-case
//                   float-decoded error, < 0.27 dB if read linearly as raw Mitchell log2).
module snapshot_beamformer #(
    parameter NUM_MICS       = 16,
    parameter NUM_PIXELS     = 121,            // 11x11 odd grid (exact (0,0) center at idx 60)
    parameter DELAY_BITS     = 7,
    parameter DATA_WIDTH     = 18,
    parameter MAX_DELAY      = 64,
    parameter INTEGRATE_LOG2 = 7,              // 128 integration samples per snapshot
    parameter WARMUP_SAMPLES = 128,
    parameter DELAY_ROM_FILE = "delay_rom.hex"
)(
    input  wire                        clk_96m,
    input  wire                        rst_n,
    input  wire                        pcm_valid,
    input  wire [3:0]                  pcm_ch_idx,
    input  wire signed [DATA_WIDTH-1:0] pcm_out,
    output reg                         pixel_valid,
    output reg  [6:0]                  pixel_idx,
    output reg  [15:0]                 pixel_energy,
    output reg                         frame_done,
    output reg  [15:0]                 frame_id,
    output reg  [15:0]                 peak_energy_out
);

    localparam integer INT_LEN        = (1 << INTEGRATE_LOG2);
    localparam integer CAPTURE_LEN      = MAX_DELAY + INT_LEN;
    localparam integer CAPTURE_LAST_INT = CAPTURE_LEN - 1;
    localparam [8:0]   CAPTURE_LAST     = CAPTURE_LAST_INT[8:0];
    localparam integer POWER_ACC_BITS = 36 + INTEGRATE_LOG2 + 1;

    localparam [2:0] ST_WARMUP   = 3'd0,
                     ST_CAPTURE  = 3'd1,
                     ST_LOAD_PX  = 3'd2,
                     ST_SWEEP    = 3'd3,
                     ST_DRAIN    = 3'd4,
                     ST_LOG1     = 3'd5,
                     ST_LOG2     = 3'd6,
                     ST_SYNC_CAP = 3'd7;

    // 4096 x 18 synchronous BSRAM (16 channels x 256 samples)
    (* ram_style = "block" *)
    reg signed [DATA_WIDTH-1:0] sample_ram [0:4095];

    reg [NUM_MICS*DELAY_BITS-1:0] delay_rom [0:NUM_PIXELS-1];

    `ifndef SYNTHESIS
    integer init_i;
    initial begin
        for (init_i = 0; init_i < 4096; init_i = init_i + 1)
            sample_ram[init_i] = {DATA_WIDTH{1'b0}};
    end
    `endif

    initial begin
        $readmemh(DELAY_ROM_FILE, delay_rom);
    end

    reg [2:0]  state;
    reg [15:0] warmup_cnt;
    reg [8:0]  wr_sample;
    reg [6:0]  cur_pixel;
    reg [15:0] cur_frame_id;
    reg [15:0] cur_peak_energy;

    reg [NUM_MICS*DELAY_BITS-1:0] cur_delays;
    reg [8:0]  samp_idx;
    reg [4:0]  rd_ch;
    reg [4:0]  pipe_cnt;
    reg signed [21:0] acc_sum;

    // Pipelined squarer & accumulator
    reg               bs_valid;
    reg signed [17:0] bs_18_reg;
    reg               sq_valid;
    reg [35:0]        sq_reg;
    reg [POWER_ACC_BITS-1:0] acc_power;
    reg [2:0]         drain_cnt;

    // 2-stage Mitchell log2 encoder registers
    reg [35:0] mean_pwr_reg;
    reg [5:0]  msb_idx_reg;
    reg        pwr_nz_reg;

    // RAM write & synchronous read
    wire        wr_en   = (state == ST_CAPTURE) && pcm_valid;
    wire [11:0] wr_addr = {pcm_ch_idx, wr_sample[7:0]};

    wire [DELAY_BITS-1:0] ch_delay = cur_delays[rd_ch[3:0]*DELAY_BITS +: DELAY_BITS];
    wire [7:0]            rd_s_ptr = samp_idx[7:0] - {1'b0, ch_delay};
    wire [11:0]           rd_addr  = {rd_ch[3:0], rd_s_ptr};

    reg signed [DATA_WIDTH-1:0] ram_rdata;
    always @(posedge clk_96m) begin
        if (wr_en)
            sample_ram[wr_addr] <= pcm_out;
        ram_rdata <= sample_ram[rd_addr];
    end

    // Combinational mean power clamp to 36-bit unsigned
    wire [POWER_ACC_BITS-1:0] mean_shifted = acc_power >> INTEGRATE_LOG2;
    wire [35:0] mean_power_comb = (|mean_shifted[POWER_ACC_BITS-1:36]) ? 36'hFFFFFFFFF
                                                                       : mean_shifted[35:0];

    // Priority encoder for Stage 1 of Mitchell log2
    integer bi;
    reg [5:0] msb_comb;
    always @(*) begin
        msb_comb = 6'd0;
        for (bi = 0; bi < 36; bi = bi + 1) begin
            if (mean_power_comb[bi])
                msb_comb = bi[5:0];
        end
    end

    // Barrel shift mantissa for Stage 2 of Mitchell log2
    reg [35:0] shifted_pwr;
    reg [9:0]  mant_comb;
    reg [5:0]  exp_comb;
    reg [15:0] log2_code_comb;
    always @(*) begin
        shifted_pwr    = 36'd0;
        mant_comb      = 10'd0;
        exp_comb       = 6'd0;
        log2_code_comb = 16'd0;
        if (pwr_nz_reg) begin
            exp_comb = msb_idx_reg + 6'd1;
            if (msb_idx_reg >= 6'd10)
                shifted_pwr = mean_pwr_reg >> (msb_idx_reg - 6'd10);
            else
                shifted_pwr = mean_pwr_reg << (6'd10 - msb_idx_reg);
            mant_comb      = shifted_pwr[9:0];
            log2_code_comb = {exp_comb, mant_comb};
        end
    end

    wire [35:0] sq_prod = bs_18_reg * bs_18_reg;
    wire signed [21:0] beam_sum_full = acc_sum + {{4{ram_rdata[DATA_WIDTH-1]}}, ram_rdata};
    wire _unused_ok = &{1'b0, beam_sum_full[3:0], shifted_pwr[35:10]};

    always @(posedge clk_96m or negedge rst_n) begin
        if (!rst_n) begin
            state           <= ST_WARMUP;
            warmup_cnt      <= 16'd0;
            wr_sample       <= 9'd0;
            cur_pixel       <= 7'd0;
            cur_frame_id    <= 16'd0;
            cur_peak_energy <= 16'd0;
            cur_delays      <= {(NUM_MICS*DELAY_BITS){1'b0}};
            samp_idx        <= 9'd0;
            rd_ch           <= 5'd0;
            pipe_cnt        <= 5'd0;
            acc_sum         <= 22'sd0;
            bs_valid        <= 1'b0;
            bs_18_reg       <= 18'sd0;
            sq_valid        <= 1'b0;
            sq_reg          <= 36'd0;
            acc_power       <= {POWER_ACC_BITS{1'b0}};
            drain_cnt       <= 3'd0;
            mean_pwr_reg    <= 36'd0;
            msb_idx_reg     <= 6'd0;
            pwr_nz_reg      <= 1'b0;
            pixel_valid     <= 1'b0;
            pixel_idx       <= 7'd0;
            pixel_energy    <= 16'd0;
            frame_done      <= 1'b0;
            frame_id        <= 16'd0;
            peak_energy_out <= 16'd0;
        end else begin
            pixel_valid <= 1'b0;
            frame_done  <= 1'b0;
            bs_valid    <= 1'b0;

            // Always advance squarer -> accumulator pipeline
            sq_valid <= bs_valid;
            if (bs_valid)
                sq_reg <= sq_prod;
            if (sq_valid)
                acc_power <= acc_power + {{(POWER_ACC_BITS-36){1'b0}}, sq_reg};

            case (state)
                ST_WARMUP: begin
                    if (pcm_valid && (pcm_ch_idx == 4'd15)) begin
                        if (warmup_cnt >= WARMUP_SAMPLES - 1) begin
                            warmup_cnt <= 16'd0;
                            wr_sample  <= 9'd0;
                            state      <= ST_CAPTURE;
                        end else begin
                            warmup_cnt <= warmup_cnt + 16'd1;
                        end
                    end
                end

                ST_CAPTURE: begin
                    if (pcm_valid && (pcm_ch_idx == 4'd15)) begin
                        if (wr_sample == CAPTURE_LAST) begin
                            wr_sample       <= 9'd0;
                            cur_pixel       <= 7'd0;
                            cur_peak_energy <= 16'd0;
                            state           <= ST_LOAD_PX;
                        end else begin
                            wr_sample <= wr_sample + 9'd1;
                        end
                    end
                end

                ST_LOAD_PX: begin
                    cur_delays <= delay_rom[cur_pixel];
                    samp_idx   <= MAX_DELAY[8:0];
                    rd_ch      <= 5'd0;
                    pipe_cnt   <= 5'd0;
                    acc_sum    <= 22'sd0;
                    acc_power  <= {POWER_ACC_BITS{1'b0}};
                    drain_cnt  <= 3'd0;
                    state      <= ST_SWEEP;
                end

                ST_SWEEP: begin
                    pipe_cnt <= pipe_cnt + 5'd1;
                    if (rd_ch < 5'd15)
                        rd_ch <= rd_ch + 5'd1;

                    if (pipe_cnt >= 5'd1 && pipe_cnt <= 5'd15)
                        acc_sum <= acc_sum + {{4{ram_rdata[DATA_WIDTH-1]}}, ram_rdata};

                    if (pipe_cnt == 5'd16) begin
                        // Complete 16-ch sum (exact bit-for-bit arithmetic right shift >>> 4)
                        bs_valid  <= 1'b1;
                        bs_18_reg <= beam_sum_full[21:4];
                        pipe_cnt  <= 5'd0;
                        rd_ch     <= 5'd0;
                        acc_sum   <= 22'sd0;

                        if (samp_idx == CAPTURE_LAST) begin
                            state     <= ST_DRAIN;
                            drain_cnt <= 3'd0;
                        end else begin
                            samp_idx <= samp_idx + 9'd1;
                        end
                    end
                end

                ST_DRAIN: begin
                    if (drain_cnt == 3'd3)
                        state <= ST_LOG1;
                    else
                        drain_cnt <= drain_cnt + 3'd1;
                end

                ST_LOG1: begin
                    mean_pwr_reg <= mean_power_comb;
                    msb_idx_reg  <= msb_comb;
                    pwr_nz_reg   <= (mean_power_comb != 36'd0);
                    state        <= ST_LOG2;
                end

                ST_LOG2: begin
                    pixel_valid  <= 1'b1;
                    pixel_idx    <= cur_pixel;
                    pixel_energy <= log2_code_comb;
                    if (log2_code_comb > cur_peak_energy)
                        cur_peak_energy <= log2_code_comb;

                    if (cur_pixel == NUM_PIXELS - 1) begin
                        frame_done      <= 1'b1;
                        frame_id        <= cur_frame_id;
                        cur_frame_id    <= cur_frame_id + 16'd1;
                        peak_energy_out <= (log2_code_comb > cur_peak_energy) ? log2_code_comb : cur_peak_energy;
                        wr_sample       <= 9'd0;
                        state           <= ST_SYNC_CAP;
                    end else begin
                        cur_pixel <= cur_pixel + 7'd1;
                        state     <= ST_LOAD_PX;
                    end
                end

                ST_SYNC_CAP: begin
                    // Align next capture boundary cleanly to ch 0 so sample_ram[*, 0] never holds stale data
                    if (pcm_valid && (pcm_ch_idx == 4'd15)) begin
                        wr_sample <= 9'd0;
                        state     <= ST_CAPTURE;
                    end
                end

                default: state <= ST_WARMUP;
            endcase
        end
    end

endmodule
