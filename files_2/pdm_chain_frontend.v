`timescale 1ns / 1ps

module pdm_chain_frontend #(
    parameter NUM_MICS = 16,
    // Exact Q3.14 (18-bit signed) coefficients from biquad_coeffs.txt
    parameter signed [17:0] SEC0_B0  =  18'sd156,
    parameter signed [17:0] SEC0_FB1 =  18'sd27285,
    parameter signed [17:0] SEC0_FB2 = -18'sd13711,

    parameter signed [17:0] SEC1_B0  =  18'sd16384,
    parameter signed [17:0] SEC1_FB1 =  18'sd29706,
    parameter signed [17:0] SEC1_FB2 = -18'sd14560,
    parameter               ENABLE_CIC_COMP = 0
)(
    input  wire               clk_96m,      // 96.0 MHz system clock (20x 4.8 MHz)
    input  wire               rst_n,        // Active-low reset
    input  wire               pdm_valid_in, // Pulses at 4.8 MHz when new PDM bit pair arrives
    input  wire [NUM_MICS-1:0] pdm_bits_in, // 16 mic bits (1 -> +1, 0 -> -1)

    // CIC N=4, R=8 output (14-bit signed, matches cic_n4_out.hex)
    output reg                cic_valid,
    output reg  signed [13:0] cic_ch0_dbg,

    // Biquad Cascade output (18-bit signed, matches biquad_out.hex)
    output reg                pcm_valid,
    output reg  [3:0]         pcm_ch_idx,
    output reg  signed [17:0] pcm_out
);

    reg [2:0] dec_cnt;
    reg       comb_strobe;

    always @(posedge clk_96m or negedge rst_n) begin
        if (!rst_n) begin
            dec_cnt     <= 3'd0;
            comb_strobe <= 1'b0;
        end else begin
            comb_strobe <= 1'b0;
            if (pdm_valid_in) begin
                if (dec_cnt == 3'd0)
                    comb_strobe <= 1'b1; // Sample 0, 8, 16, 24...
                dec_cnt <= dec_cnt + 3'd1;
            end
        end
    end

    reg signed [13:0] cic_out_reg [0:NUM_MICS-1];

    genvar m;
    generate
        for (m = 0; m < NUM_MICS; m = m + 1) begin : gen_cic
            wire signed [13:0] x_pm1 = pdm_bits_in[m] ? 14'sd1 : -14'sd1;

            reg  signed [13:0] i1, i2, i3, i4;
            wire signed [13:0] i1_nxt = i1 + x_pm1;
            wire signed [13:0] i2_nxt = i2 + i1_nxt;
            wire signed [13:0] i3_nxt = i3 + i2_nxt;
            wire signed [13:0] i4_nxt = i4 + i3_nxt;

            reg  signed [13:0] d1, d2, d3, d4;
            wire signed [13:0] c1 = i4_nxt - d1;
            wire signed [13:0] c2 = c1 - d2;
            wire signed [13:0] c3 = c2 - d3;
            wire signed [13:0] c4 = c3 - d4;

            always @(posedge clk_96m or negedge rst_n) begin
                if (!rst_n) begin
                    i1 <= 14'sd0; i2 <= 14'sd0; i3 <= 14'sd0; i4 <= 14'sd0;
                    d1 <= 14'sd0; d2 <= 14'sd0; d3 <= 14'sd0; d4 <= 14'sd0;
                    cic_out_reg[m] <= 14'sd0;
                end else if (pdm_valid_in) begin
                    i1 <= i1_nxt;
                    i2 <= i2_nxt;
                    i3 <= i3_nxt;
                    i4 <= i4_nxt;
                    if (dec_cnt == 3'd0) begin
                        d1 <= i4_nxt;
                        d2 <= c1;
                        d3 <= c2;
                        d4 <= c3;
                        cic_out_reg[m] <= c4;
                    end
                end
            end
        end
    endgenerate

    wire signed [13:0] cic_comp_out [0:NUM_MICS-1];
    wire signed [13:0] biquad_in_sample [0:NUM_MICS-1];
    genvar mc;
    generate
        for (mc = 0; mc < NUM_MICS; mc = mc + 1) begin : gen_comp
            cic_compensator comp_inst (
                .clk       (clk_96m),
                .rst_n     (rst_n),
                .valid_in  (comb_strobe),
                .din       (cic_out_reg[mc]),
                .valid_out (),
                .dout      (cic_comp_out[mc])
            );
            assign biquad_in_sample[mc] = ENABLE_CIC_COMP ? cic_comp_out[mc] : cic_out_reg[mc];
        end
    endgenerate

    always @(posedge clk_96m or negedge rst_n) begin
        if (!rst_n) begin
            cic_valid   <= 1'b0;
            cic_ch0_dbg <= 14'sd0;
        end else begin
            cic_valid <= comb_strobe;
            if (comb_strobe)
                cic_ch0_dbg <= cic_out_reg[0];
        end
    end

    // =========================================================================
    // STAGE 2: 16-channel time-multiplexed DF-I biquad cascade (96 cycles / sample)
    // State storage: channels are ALWAYS visited in order 0..15, so no random
    // access is needed. Each section keeps a 16-deep ring; the head is the channel
    // being processed and every commit rotates the ring by one channel.
    // Packed per channel: [71:54]=y2  [53:36]=y1  [35:18]=x2  [17:0]=x1
    // (Invariant: every comb_strobe must run all 16 channels, or the rings misalign.)
    // =========================================================================
    // State storage: 32x72 dual-port distributed RAM (saves 2,304 flip-flops vs shift rings)
    // Addr: {sec_idx, ch_idx} -> 0..15 = sec0, 16..31 = sec1
    // Packed per channel: [71:54]=y2  [53:36]=y1  [35:18]=x2  [17:0]=x1
    // =========================================================================
    reg        tdm_active;
    reg [3:0]  ch_idx;
    reg        sec_idx;   // 0 = sec0, 1 = sec1
    reg [1:0]  step;      // 0 = feed-forward, 1 = fb1*y1, 2 = fb2*y2
    reg signed [17:0] xn_reg;
    reg signed [37:0] acc;

    wire [4:0]  state_addr = {sec_idx, ch_idx};
    wire        state_we   = tdm_active && (step == 2'd2);
    wire [71:0] head_w;

    biquad_state_ram state_ram_inst (
        .clk    (clk_96m),
        .we     (state_we),
        .addr_r (state_addr),
        .addr_w (state_addr),
        .din    (new_state),
        .dout   (head_w)
    );
    wire signed [17:0] st_x1  = head_w[17:0];
    wire signed [17:0] st_x2  = head_w[35:18];
    wire signed [17:0] st_y1  = head_w[53:36];
    wire signed [17:0] st_y2  = head_w[71:54];

    // Pre-adder for symmetric feed-forward taps: (x0 +/- 2*x1 + x2)
    wire signed [19:0] x0_ext = {{2{xn_reg[17]}}, xn_reg};
    wire signed [19:0] x1_ext = {{2{st_x1[17]}}, st_x1};
    wire signed [19:0] x2_ext = {{2{st_x2[17]}}, st_x2};
    wire signed [19:0] ff_sum = sec_idx ? (x0_ext - (x1_ext <<< 1) + x2_ext)
                                        : (x0_ext + (x1_ext <<< 1) + x2_ext);

    reg signed [19:0] mul_a;
    reg signed [17:0] mul_b;
    wire signed [37:0] mul_p = mul_a * mul_b;

    always @(*) begin
        mul_a = 20'sd0;
        mul_b = 18'sd0;
        case (step)
            2'd0: begin
                mul_a = ff_sum;
                mul_b = sec_idx ? SEC1_B0 : SEC0_B0;
            end
            2'd1: begin
                mul_a = {{2{st_y1[17]}}, st_y1};
                mul_b = sec_idx ? SEC1_FB1 : SEC0_FB1;
            end
            2'd2: begin
                mul_a = {{2{st_y2[17]}}, st_y2};
                mul_b = sec_idx ? SEC1_FB2 : SEC0_FB2;
            end
            default: ;
        endcase
    end

    // Round (+8192), >>>14, saturate to 18-bit signed
    wire signed [37:0] mac_final   = acc + mul_p;
    wire signed [23:0] rounded_shr = (mac_final + 38'sd8192) >>> 14;
    wire signed [17:0] yn_sat = (rounded_shr >  24'sd131071) ? 18'sh1FFFF :   // +131071
                                (rounded_shr < -24'sd131072) ? 18'sh20000 :   // -131072
                                 rounded_shr[17:0];

    wire [71:0] new_state = {st_y1, yn_sat, st_x1, xn_reg};   // {y2,y1,x2,x1}

    always @(posedge clk_96m or negedge rst_n) begin
        if (!rst_n) begin
            tdm_active <= 1'b0;
            ch_idx     <= 4'd0;
            sec_idx    <= 1'b0;
            step       <= 2'd0;
            xn_reg     <= 18'sd0;
            acc        <= 38'sd0;
            pcm_valid  <= 1'b0;
            pcm_ch_idx <= 4'd0;
            pcm_out    <= 18'sd0;
        end else begin
            pcm_valid <= 1'b0;

            if (comb_strobe) begin
                tdm_active <= 1'b1;
                ch_idx     <= 4'd0;
                sec_idx    <= 1'b0;
                step       <= 2'd0;
                xn_reg     <= {biquad_in_sample[0], 4'b0000};     // GUARD = 4
            end else if (tdm_active) begin
                case (step)
                    2'd0: begin
                        acc  <= mul_p;
                        step <= 2'd1;
                    end
                    2'd1: begin
                        acc  <= acc + mul_p;
                        step <= 2'd2;
                    end
                    2'd2: begin
                        step <= 2'd0;
                        if (!sec_idx) begin
                            xn_reg  <= yn_sat;                // cascade into section 1
                            sec_idx <= 1'b1;
                        end else begin
                            pcm_valid  <= 1'b1;
                            pcm_ch_idx <= ch_idx;
                            pcm_out    <= yn_sat;
                            sec_idx    <= 1'b0;
                            if (ch_idx == 4'd15) begin
                                tdm_active <= 1'b0;
                            end else begin
                                ch_idx <= ch_idx + 4'd1;
                                xn_reg <= {biquad_in_sample[ch_idx + 4'd1], 4'b0000};
                            end
                        end
                    end
                    default: step <= 2'd0;
                endcase
            end
        end
    end
endmodule
