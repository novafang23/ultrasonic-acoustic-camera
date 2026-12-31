`timescale 1ns / 1ps

// 16-Channel Ultrasonic PDM Front-End
//   Stage 1a: 16x Hogenauer CIC integrators (N=4, R=8, 4.8 MHz -> 600 kHz)
//   Stage 1b: 16x CIC combs (registered 1-cycle pipeline split from integrators)
//   Stage 1c: Optional 16x zero-DSP CSD 3-tap CIC droop compensator (ENABLE_CIC_COMP=1)
//   Stage 2 : Pipelined 1-DSP TDM 2-section DF-I Butterworth bandpass (25-45 kHz, Q3.14)
//             Uses exact 160 of 160 clock cycles/sample (16 ch x 10 cycles/ch, 0 spare cycles)
//             with full M-reg/P-reg/writeback pipelining and 32-cycle warm-reset RAM clear.
module pdm_chain_frontend #(
    parameter NUM_MICS = 16,
    parameter signed [17:0] SEC0_B0  =  18'sd156,
    parameter signed [17:0] SEC0_FB1 =  18'sd27285,
    parameter signed [17:0] SEC0_FB2 = -18'sd13711,
    parameter signed [17:0] SEC1_B0  =  18'sd16384,
    parameter signed [17:0] SEC1_FB1 =  18'sd29706,
    parameter signed [17:0] SEC1_FB2 = -18'sd14560,
    parameter               ENABLE_CIC_COMP = 1
)(
    input  wire                clk_96m,
    input  wire                rst_n,
    input  wire                pdm_valid_in,
    input  wire [NUM_MICS-1:0] pdm_bits_in,
    output reg                 cic_valid,
    output reg  signed [13:0]  cic_ch0_dbg,
    output reg                 pcm_valid,
    output reg  [3:0]          pcm_ch_idx,
    output reg  signed [17:0]  pcm_out
);

    // -------------------------------------------------------------------------
    // Warm-reset RAM clear FSM (32 cycles = 0.33 us on rst_n release)
    // -------------------------------------------------------------------------
    reg       clr_active;
    reg [4:0] clr_addr;

    always @(posedge clk_96m) begin
        if (!rst_n) begin
            clr_active <= 1'b1;
            clr_addr   <= 5'd0;
        end else if (clr_active) begin
            if (clr_addr == 5'd31)
                clr_active <= 1'b0;
            else
                clr_addr <= clr_addr + 5'd1;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 1a/1b: Fully Pipelined CIC N=4, R=8 (1 single 14-bit add/sub per 96 MHz cycle)
    //   Cycles 0..3 after pdm_valid_in (every 20 cycles): i1 -> i2 -> i3 -> i4
    //   Cycles 4..7 on decimated samples (every 160 cycles): c1 -> c2 -> c3 -> c4
    //   Cycle 8: comb_strobe pulses (exact 160-cycle period, zero multicycle constraints needed)
    // -------------------------------------------------------------------------
    reg [2:0] dec_cnt;
    reg       int_s2, int_s3, int_s4;
    reg       dec_at_s2, dec_at_s3, dec_at_s4;
    reg       comb_s1, comb_s2, comb_s3, comb_s4;
    reg       comb_strobe;

    always @(posedge clk_96m) begin
        if (!rst_n) begin
            dec_cnt     <= 3'd0;
            int_s2      <= 1'b0;
            int_s3      <= 1'b0;
            int_s4      <= 1'b0;
            dec_at_s2   <= 1'b0;
            dec_at_s3   <= 1'b0;
            dec_at_s4   <= 1'b0;
            comb_s1     <= 1'b0;
            comb_s2     <= 1'b0;
            comb_s3     <= 1'b0;
            comb_s4     <= 1'b0;
            comb_strobe <= 1'b0;
        end else begin
            int_s2      <= 1'b0;
            int_s3      <= 1'b0;
            int_s4      <= 1'b0;
            dec_at_s2   <= 1'b0;
            dec_at_s3   <= 1'b0;
            dec_at_s4   <= 1'b0;
            comb_s1     <= 1'b0;
            comb_s2     <= 1'b0;
            comb_s3     <= 1'b0;
            comb_s4     <= 1'b0;
            comb_strobe <= 1'b0;
            if (!clr_active) begin
                if (pdm_valid_in) begin
                    int_s2    <= 1'b1;
                    dec_at_s2 <= (dec_cnt == 3'd0);
                    dec_cnt   <= dec_cnt + 3'd1;
                end
                if (int_s2) begin
                    int_s3    <= 1'b1;
                    dec_at_s3 <= dec_at_s2;
                end
                if (int_s3) begin
                    int_s4    <= 1'b1;
                    dec_at_s4 <= dec_at_s3;
                end
                if (int_s4 && dec_at_s4)
                    comb_s1 <= 1'b1;
                if (comb_s1)
                    comb_s2 <= 1'b1;
                if (comb_s2)
                    comb_s3 <= 1'b1;
                if (comb_s3)
                    comb_s4 <= 1'b1;
                if (comb_s4)
                    comb_strobe <= 1'b1;
            end
        end
    end

    reg signed [13:0] cic_out_reg [0:NUM_MICS-1];

    genvar m;
    generate
        for (m = 0; m < NUM_MICS; m = m + 1) begin : gen_cic
            wire signed [13:0] x_pm1 = pdm_bits_in[m] ? 14'sd1 : -14'sd1;
            reg  signed [13:0] i1, i2, i3, i4;
            reg  signed [13:0] c1, c2, c3;
            reg  signed [13:0] d1, d2, d3, d4;

            always @(posedge clk_96m) begin
                if (!rst_n) begin
                    i1 <= 14'sd0; i2 <= 14'sd0; i3 <= 14'sd0; i4 <= 14'sd0;
                    c1 <= 14'sd0; c2 <= 14'sd0; c3 <= 14'sd0;
                    d1 <= 14'sd0; d2 <= 14'sd0; d3 <= 14'sd0; d4 <= 14'sd0;
                    cic_out_reg[m] <= 14'sd0;
                end else if (!clr_active) begin
                    if (pdm_valid_in)
                        i1 <= i1 + x_pm1;
                    if (int_s2)
                        i2 <= i2 + i1;
                    if (int_s3)
                        i3 <= i3 + i2;
                    if (int_s4)
                        i4 <= i4 + i3;

                    if (comb_s1) begin
                        c1 <= i4 - d1;
                        d1 <= i4;
                    end
                    if (comb_s2) begin
                        c2 <= c1 - d2;
                        d2 <= c1;
                    end
                    if (comb_s3) begin
                        c3 <= c2 - d3;
                        d3 <= c2;
                    end
                    if (comb_s4) begin
                        cic_out_reg[m] <= c3 - d4;
                        d4             <= c3;
                    end
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stage 1c: Optional 3-tap zero-DSP CIC droop compensator
    // -------------------------------------------------------------------------
    wire signed [13:0] biquad_in_sample [0:NUM_MICS-1];
    wire               comp_valid_vec   [0:NUM_MICS-1];

    genvar mc;
    generate
        if (ENABLE_CIC_COMP != 0) begin : gen_comp_en
            for (mc = 0; mc < NUM_MICS; mc = mc + 1) begin : gen_comp
                cic_compensator u_comp (
                    .clk       (clk_96m),
                    .rst_n     (rst_n),
                    .valid_in  (comb_strobe),
                    .din       (cic_out_reg[mc]),
                    .valid_out (comp_valid_vec[mc]),
                    .dout      (biquad_in_sample[mc])
                );
            end
        end else begin : gen_comp_bypass
            for (mc = 0; mc < NUM_MICS; mc = mc + 1) begin : gen_bypass
                assign comp_valid_vec[mc]   = comb_strobe;
                assign biquad_in_sample[mc] = cic_out_reg[mc];
            end
        end
    endgenerate

    wire tdm_start = (ENABLE_CIC_COMP != 0) ? comp_valid_vec[0] : comb_strobe;

    always @(posedge clk_96m) begin
        if (!rst_n) begin
            cic_valid   <= 1'b0;
            cic_ch0_dbg <= 14'sd0;
        end else begin
            cic_valid <= comb_strobe;
            if (comb_strobe)
                cic_ch0_dbg <= cic_out_reg[0];
        end
    end

    // -------------------------------------------------------------------------
    // Stage 2: Pipelined 1-DSP TDM 2-section DF-I biquad (exact 160/160 cycles, 0 spare)
    //   sec0: steps 0..4 (5 cycles, feeds cascaded yn_sat into sec1)
    //   sec1: steps 0..4 (5 cycles, writeback overlapped via wb_pending onto ch+1 step 0)
    //   ch15 writeback (addr_w=31) overlaps next sample's ch0 tdm_start read (addr_r=0)
    //   on cycle 160 (hazard-free, zero spare margin).
    // -------------------------------------------------------------------------
    reg               tdm_active;
    reg [3:0]         ch_idx;
    reg               sec_idx;
    reg [2:0]         step;
    reg signed [17:0] xn_reg;
    reg signed [17:0] mul_a_reg;
    reg signed [17:0] mul_b_reg;
    reg signed [35:0] mul_p_reg;
    reg signed [19:0] sec1_ff_a_reg;
    reg signed [17:0] sec1_x1_reg;
    reg signed [19:0] sec1_ff_reg;
    reg signed [37:0] acc;

    // Registered overlapped writeback stage for sec1 (zero RAM hazard vs sec0 ch+1)
    reg               wb_pending;
    reg [3:0]         wb_ch_idx;
    reg signed [17:0] wb_xn;
    reg signed [17:0] wb_x1;
    reg signed [17:0] wb_y1;
    reg signed [37:0] wb_mac;

    // Single shared 18x18 signed DSP multiplier (unified CE=1 across mul_a/b/p infers hard MULT18X18)
    wire signed [35:0] mul_prod       = mul_a_reg * mul_b_reg;

    always @(posedge clk_96m) begin
        if (!rst_n)
            mul_p_reg <= 36'sd0;
        else
            mul_p_reg <= mul_prod;
    end

    // Sign-extended 18x18 multiplier product for 38-bit MAC accumulation
    wire signed [37:0] mul_p_ext      = {{2{mul_p_reg[35]}}, mul_p_reg};

    // Combinational saturate helpers (rounding +8192 is pre-loaded into acc at step 2
    // so step 4 performs only ONE 38-bit add + zero-carry 7-bit overflow check)
    wire signed [37:0] sec0_mac_final = acc + mul_p_ext;
    wire signed [23:0] sec0_shr       = $signed(sec0_mac_final[37:14]);
    wire               sec0_ovf_pos   = !sec0_shr[23] && (|sec0_shr[22:17]);
    wire               sec0_ovf_neg   =  sec0_shr[23] && !(&sec0_shr[22:17]);
    wire signed [17:0] sec0_yn_sat    = sec0_ovf_pos ? 18'sh1FFFF :
                                        sec0_ovf_neg ? 18'sh20000 :
                                                       sec0_shr[17:0];

    wire signed [23:0] wb_shr         = $signed(wb_mac[37:14]);
    wire               wb_ovf_pos     = !wb_shr[23] && (|wb_shr[22:17]);
    wire               wb_ovf_neg     =  wb_shr[23] && !(&wb_shr[22:17]);
    wire signed [17:0] wb_yn_sat      = wb_ovf_pos ? 18'sh1FFFF :
                                        wb_ovf_neg ? 18'sh20000 :
                                                     wb_shr[17:0];
    wire               _unused_ok     = &{1'b0, sec0_mac_final[13:0], wb_mac[13:0], s0_maj[16], SEC1_B0};

    wire [4:0]  state_addr_r = {sec_idx, ch_idx};
    wire        sec0_we      = tdm_active && !sec_idx && (step == 3'd4);
    wire        state_we     = wb_pending || sec0_we;
    wire [4:0]  state_addr_w = wb_pending ? {1'b1, wb_ch_idx} : {1'b0, ch_idx};
    wire [71:0] head_w;

    wire signed [17:0] st_x1 = head_w[17:0];
    wire signed [17:0] st_x2 = head_w[35:18];
    wire signed [17:0] st_y1 = head_w[53:36];
    wire signed [17:0] st_y2 = head_w[71:54];

    wire [71:0] state_din = wb_pending ? {wb_y1, wb_yn_sat, wb_x1, wb_xn}
                                       : {st_y1, sec0_yn_sat, st_x1, xn_reg};

    biquad_state_ram u_state_ram (
        .clk      (clk_96m),
        .clr_en   (clr_active),
        .clr_addr (clr_addr),
        .we       (state_we),
        .addr_r   (state_addr_r),
        .addr_w   (state_addr_w),
        .din      (state_din),
        .dout     (head_w)
    );

    // True single 18x18 DSP feedforward sums:
    //   sec0: 3:2 CSA + single 17-bit adder for x0 + 2*x1 + x2 (product shifted <<< 4 later).
    //   sec1: pipelined across step 0 (x0 + x2) and step 1 (- 2*x1); SEC1_B0 = 2^14 is exact shift.
    wire signed [13:0] cur_x0_14 = tdm_start ? biquad_in_sample[0] : xn_reg[17:4];
    wire [16:0] s0_a             = {{3{cur_x0_14[13]}}, cur_x0_14};
    wire [16:0] s0_b2            = {{2{st_x1[17]}}, st_x1[17:4], 1'b0};
    wire [16:0] s0_c             = {{3{st_x2[17]}}, st_x2[17:4]};
    wire [16:0] s0_csa_sum       = s0_a ^ s0_b2 ^ s0_c;
    wire [16:0] s0_maj           = (s0_a & s0_b2) | (s0_a & s0_c) | (s0_b2 & s0_c);
    wire [16:0] s0_csa_carry     = {s0_maj[15:0], 1'b0};
    wire signed [16:0] ff_sum_s0 = $signed(s0_csa_sum) + $signed(s0_csa_carry);

    wire signed [19:0] x0_ext    = $signed({{2{xn_reg[17]}}, xn_reg});
    wire signed [19:0] x2_ext    = $signed({{2{st_x2[17]}}, st_x2});
    wire signed [19:0] ff_s1_a   = x0_ext + x2_ext;

    always @(posedge clk_96m) begin
        if (!rst_n) begin
            tdm_active    <= 1'b0;
            ch_idx        <= 4'd0;
            sec_idx       <= 1'b0;
            step          <= 3'd0;
            xn_reg        <= 18'sd0;
            mul_a_reg     <= 18'sd0;
            mul_b_reg     <= 18'sd0;
            sec1_ff_a_reg <= 20'sd0;
            sec1_x1_reg   <= 18'sd0;
            sec1_ff_reg   <= 20'sd0;
            acc           <= 38'sd0;
            wb_pending    <= 1'b0;
            wb_ch_idx     <= 4'd0;
            wb_xn         <= 18'sd0;
            wb_x1         <= 18'sd0;
            wb_y1         <= 18'sd0;
            wb_mac        <= 38'sd0;
            pcm_valid     <= 1'b0;
            pcm_ch_idx    <= 4'd0;
            pcm_out       <= 18'sd0;
        end else begin
            pcm_valid  <= 1'b0;
            wb_pending <= 1'b0;
            mul_a_reg  <= 18'sd0;
            mul_b_reg  <= 18'sd0;

            // Complete overlapped sec1 writeback & emit PCM output
            if (wb_pending) begin
                pcm_valid  <= 1'b1;
                pcm_ch_idx <= wb_ch_idx;
                pcm_out    <= wb_yn_sat;
            end

            if (!clr_active) begin
                if (tdm_start) begin
                    // Execute ch=0, sec=0, step=0 immediately -> exact 160-cycle II
                    tdm_active <= 1'b1;
                    ch_idx     <= 4'd0;
                    sec_idx    <= 1'b0;
                    step       <= 3'd1;
                    xn_reg     <= {biquad_in_sample[0], 4'b0000};
                    mul_a_reg  <= {ff_sum_s0[16], ff_sum_s0};
                    mul_b_reg  <= SEC0_B0;
                    acc        <= 38'sd0;
                end else if (tdm_active) begin
                    case (step)
                        3'd0: begin
                            if (sec_idx) begin
                                sec1_ff_a_reg <= ff_s1_a;
                                sec1_x1_reg   <= st_x1;
                            end else begin
                                mul_a_reg <= {ff_sum_s0[16], ff_sum_s0};
                                mul_b_reg <= SEC0_B0;
                            end
                            acc  <= 38'sd0;
                            step <= 3'd1;
                        end
                        3'd1: begin
                            if (sec_idx)
                                sec1_ff_reg <= sec1_ff_a_reg - $signed({sec1_x1_reg[17], sec1_x1_reg, 1'b0});
                            // mul_p_reg captures sec0 (ff>>>4) * b0 via shared 18x18 DSP
                            mul_a_reg <= st_y1;
                            mul_b_reg <= sec_idx ? SEC1_FB1 : SEC0_FB1;
                            step      <= 3'd2;
                        end
                        3'd2: begin
                            // Pre-load +8192 rounding offset (14'h2000 for sec1 -> zero extra adder)
                            acc       <= sec_idx ? $signed({{4{sec1_ff_reg[19]}}, sec1_ff_reg, 14'h2000})
                                                 : ((mul_p_ext <<< 4) + 38'sd8192);
                            // mul_p_reg captures fb1 * y1 via shared 18x18 DSP
                            mul_a_reg <= st_y2;
                            mul_b_reg <= sec_idx ? SEC1_FB2 : SEC0_FB2;
                            step      <= 3'd3;
                        end
                        3'd3: begin
                            acc       <= acc + mul_p_ext;             // ff + fb1
                            // mul_p_reg captures fb2 * y2 via shared 18x18 DSP
                            step      <= 3'd4;
                        end
                        3'd4: begin
                            step <= 3'd0;
                            if (!sec_idx) begin
                                // sec0 RAM write occurs combinationally via sec0_we
                                xn_reg  <= sec0_yn_sat;
                                sec_idx <= 1'b1;
                            end else begin
                                // Overlap sec1 round/sat/write onto next channel step 0
                                wb_pending <= 1'b1;
                                wb_ch_idx  <= ch_idx;
                                wb_xn      <= xn_reg;
                                wb_x1      <= st_x1;
                                wb_y1      <= st_y1;
                                wb_mac     <= acc + mul_p_ext;
                                sec_idx    <= 1'b0;
                                if (ch_idx == 4'd15) begin
                                    tdm_active <= 1'b0;
                                    ch_idx     <= 4'd0;
                                end else begin
                                    ch_idx <= ch_idx + 4'd1;
                                    xn_reg <= {biquad_in_sample[ch_idx + 4'd1], 4'b0000};
                                end
                            end
                        end
                        default: step <= 3'd0;
                    endcase
                end
            end
        end
    end

    `ifndef SYNTHESIS
    // synthesis translate_off
    initial begin
        if (SEC1_B0 != 18'sd16384) begin
            $display("FATAL: pdm_chain_frontend requires SEC1_B0 == 16384 (2^14) for single-18x18-DSP shift path, got %0d", SEC1_B0);
            $finish;
        end
    end

    always @(posedge clk_96m) begin
        if (!rst_n) begin
            // Sync reset matches rest of module (keeps Verilator SYNCASYNCNET clean)
        end else if (!clr_active && tdm_start && (tdm_active || ({sec_idx, ch_idx} != 5'd0))) begin
            $display("FATAL: pdm_chain_frontend TDM overrun/addr error (tdm_active=%0d ch=%0d sec=%0d step=%0d)",
                     tdm_active, ch_idx, sec_idx, step);
            $finish;
        end
    end
    // synthesis translate_on
    `endif

endmodule
