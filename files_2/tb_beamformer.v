`timescale 1ns / 1ps

module tb_beamformer;
    reg clk = 0; always #5.208 clk = ~clk; // 96 MHz
    reg rst_n = 0;
    reg pcm_valid = 0;
    reg [3:0] pcm_ch_idx = 0;
    reg signed [17:0] pcm_out = 0;
    reg [16*7-1:0] steer_delays = 0;
    reg dwell_enable = 0;

    wire beam_valid;
    wire signed [21:0] beam_sum;
    wire beam_power_valid;
    wire [31:0] beam_power;

    das_beamformer #(
        .NUM_MICS(16),
        .DELAY_BITS(7),
        .DWELL_LOG2(6) // 64-sample dwell for fast exhaustive test
    ) dut (
        .clk(clk),
        .rst_n(rst_n),
        .pcm_valid(pcm_valid),
        .pcm_ch_idx(pcm_ch_idx),
        .pcm_out(pcm_out),
        .steer_delays(steer_delays),
        .dwell_enable(dwell_enable),
        .beam_valid(beam_valid),
        .beam_sum(beam_sum),
        .beam_power_valid(beam_power_valid),
        .beam_power(beam_power)
    );

    integer k, m, errors = 0;
    reg [6:0] delays_on [0:15];
    reg [6:0] delays_off [0:15];
    reg signed [17:0] ac_signal [0:16];
    reg [31:0] captured_power = 0;
    reg        got_power = 0;
    integer    beam_valid_cnt = 0;
    reg signed [21:0] last_beam_sum = 0;
    reg [31:0] pos_power, neg_power, on_target_power, off_target_power;

    task automatic push_sample_frame;
        input signed [17:0] ch0_14_val;
        input signed [17:0] ch15_val;
        begin
            for (m = 0; m < 16; m = m + 1) begin
                @(posedge clk); #1;
                pcm_valid  <= 1'b1;
                pcm_ch_idx <= m[3:0];
                pcm_out    <= (m == 15) ? ch15_val : ch0_14_val;
            end
            @(posedge clk); #1;
            pcm_valid <= 1'b0;
            repeat (30) @(posedge clk);
        end
    endtask

    always @(posedge clk) begin
        if (beam_valid) begin
            beam_valid_cnt = beam_valid_cnt + 1;
            last_beam_sum  = beam_sum;
        end
        if (beam_power_valid) begin
            captured_power = beam_power;
            got_power      = 1'b1;
        end
    end

    initial begin
        // 35 kHz wave at 600 kHz (~17 samples/period)
        ac_signal[0]  = 18'sd0;     ac_signal[1]  = 18'sd1800;  ac_signal[2]  = 18'sd3200;
        ac_signal[3]  = 18'sd3900;  ac_signal[4]  = 18'sd3600;  ac_signal[5]  = 18'sd2400;
        ac_signal[6]  = 18'sd700;   ac_signal[7]  = -18'sd1100; ac_signal[8]  = -18'sd2700;
        ac_signal[9]  = -18'sd3700; ac_signal[10] = -18'sd3800; ac_signal[11] = -18'sd3000;
        ac_signal[12] = -18'sd1400; ac_signal[13] = 18'sd400;   ac_signal[14] = 18'sd2100;
        ac_signal[15] = 18'sd3400;  ac_signal[16] = 18'sd3900;

        for (m = 0; m < 16; m = m + 1) begin
            delays_on[m]  = m * 4;            // spans up to 60 samples (checks >31 & Ch15)
            delays_off[m] = (15 - m) * 4;     // reversed delays (off-target)
        end

        repeat (5) @(posedge clk);
        rst_n = 1;
        repeat (5) @(posedge clk);

        // --- Test 1: Asymmetric Ch15 contribution + Positive DC dwell (64 samples) ---
        steer_delays = 0;
        dwell_enable = 1'b1;
        got_power = 0;
        beam_valid_cnt = 0;
        // ch0..14 = +256 (sum=3840), ch15 = +256 (sum=4096 -> trunc=64 -> sq=4096)
        // If ch15 were dropped, sum=3840 -> trunc=60 -> sq=3600!
        for (k = 0; k < 64; k = k + 1) begin
            push_sample_frame(18'sd256, 18'sd256);
            if (last_beam_sum !== 22'sd4096) begin
                $display("FAIL Test1 beam_sum k=%0d got=%0d exp=4096", k, last_beam_sum);
                errors = errors + 1;
            end
        end
        if (!got_power || beam_valid_cnt !== 64) begin
            $display("FAIL Test1 dwell count/valid got_power=%b cnt=%0d", got_power, beam_valid_cnt);
            errors = errors + 1;
        end
        pos_power = captured_power;
        if (pos_power !== 32'd4096) begin
            $display("FAIL Test1 pos_power got=%0d exp=4096 (Ch15/sample63 bug?)", pos_power);
            errors = errors + 1;
        end

        // --- Test 2: Negative DC dwell (verifies signed squaring, no unsigned wrap) ---
        dwell_enable = 1'b0;
        repeat (5) @(posedge clk);
        dwell_enable = 1'b1;
        got_power = 0;
        for (k = 0; k < 64; k = k + 1) begin
            push_sample_frame(-18'sd256, -18'sd256);
            if (last_beam_sum !== -22'sd4096) begin
                $display("FAIL Test2 neg beam_sum k=%0d got=%0d exp=-4096", k, last_beam_sum);
                errors = errors + 1;
            end
        end
        neg_power = captured_power;
        if (!got_power || neg_power !== pos_power) begin
            $display("FAIL Test2 neg_power got=%0d exp=%0d", neg_power, pos_power);
            errors = errors + 1;
        end

        // --- Test 3: True AC 35 kHz Directivity (ON-target vs OFF-target with delays up to 60) ---
        dwell_enable = 1'b0;
        for (m = 0; m < 16; m = m + 1) steer_delays[m*7 +: 7] = delays_on[m];
        // Warm up delay RAM for 80 samples with physical wavefront arrival lags (max_d - delays_on[m])
        for (k = 0; k < 80; k = k + 1) begin
            for (m = 0; m < 16; m = m + 1) begin
                @(posedge clk); #1;
                pcm_valid  <= 1'b1;
                pcm_ch_idx <= m[3:0];
                pcm_out    <= ac_signal[(k + 1700 - (60 - delays_on[m])) % 17];
            end
            @(posedge clk); #1;
            pcm_valid <= 1'b0;
            repeat (30) @(posedge clk);
        end

        // Dwell ON-target for 64 samples
        dwell_enable = 1'b1;
        got_power = 0;
        for (k = 80; k < 144; k = k + 1) begin
            for (m = 0; m < 16; m = m + 1) begin
                @(posedge clk); #1;
                pcm_valid  <= 1'b1;
                pcm_ch_idx <= m[3:0];
                pcm_out    <= ac_signal[(k + 1700 - (60 - delays_on[m])) % 17];
            end
            @(posedge clk); #1;
            pcm_valid <= 1'b0;
            repeat (30) @(posedge clk);
        end
        on_target_power = captured_power;
        if (!got_power) begin
            $display("FAIL Test3 ON-target power not asserted");
            errors = errors + 1;
        end

        // Switch to OFF-target delays and dwell for 64 samples
        dwell_enable = 1'b0;
        repeat (2) @(posedge clk);
        for (m = 0; m < 16; m = m + 1) steer_delays[m*7 +: 7] = delays_off[m];
        dwell_enable = 1'b1;
        got_power = 0;
        for (k = 144; k < 208; k = k + 1) begin
            for (m = 0; m < 16; m = m + 1) begin
                @(posedge clk); #1;
                pcm_valid  <= 1'b1;
                pcm_ch_idx <= m[3:0];
                pcm_out    <= ac_signal[(k + 1700 - (60 - delays_on[m])) % 17];
            end
            @(posedge clk); #1;
            pcm_valid <= 1'b0;
            repeat (30) @(posedge clk);
        end
        off_target_power = captured_power;
        if (!got_power) begin
            $display("FAIL Test3 OFF-target power not asserted");
            errors = errors + 1;
        end

        $display("Beamformer AC Power: ON=%0d OFF=%0d", on_target_power, off_target_power);
        if (on_target_power <= (off_target_power * 4)) begin
            $display("FAIL Test3 directivity insufficient ON=%0d OFF=%0d", on_target_power, off_target_power);
            errors = errors + 1;
        end

        if (errors == 0)
            $display("BEAMFORMER VERIFICATION: PASS (AC DIRECTIVITY VERIFIED)");
        else
            $display("BEAMFORMER VERIFICATION: FAIL (%0d errors)", errors);
        $finish;
    end
endmodule
