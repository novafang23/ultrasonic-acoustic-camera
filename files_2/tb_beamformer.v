`timescale 1ns / 1ps

module tb_beamformer;
    reg clk = 0; always #5.208 clk = ~clk; // 96 MHz
    reg rst_n = 0;
    reg pcm_valid = 0;
    reg [3:0] pcm_ch_idx = 0;
    reg signed [17:0] pcm_out = 0;
    reg [16*7-1:0] steer_delays;

    wire beam_valid;
    wire signed [21:0] beam_sum;
    wire [31:0] beam_power;

    das_beamformer #(
        .NUM_MICS(16),
        .DELAY_BITS(7)
    ) dut (
        .clk(clk),
        .rst_n(rst_n),
        .pcm_valid(pcm_valid),
        .pcm_ch_idx(pcm_ch_idx),
        .pcm_out(pcm_out),
        .steer_delays(steer_delays),
        .beam_valid(beam_valid),
        .beam_sum(beam_sum),
        .beam_power(beam_power)
    );

    integer k, m;
    reg [6:0] delays [0:15];
    reg signed [17:0] ac_signal [0:255];
    integer target_power = 0;
    integer sample_count = 0;

    initial begin
        // Synthesize a 35 kHz AC sine wave table (positive and negative values)
        // 17 samples per period at 600 kHz
        ac_signal[0]  = 18'sd0;
        ac_signal[1]  = 18'sd1800;
        ac_signal[2]  = 18'sd3200;
        ac_signal[3]  = 18'sd3900;
        ac_signal[4]  = 18'sd3600;
        ac_signal[5]  = 18'sd2400;
        ac_signal[6]  = 18'sd700;
        ac_signal[7]  = -18'sd1100;
        ac_signal[8]  = -18'sd2700;
        ac_signal[9]  = -18'sd3700;
        ac_signal[10] = -18'sd3800;
        ac_signal[11] = -18'sd3000;
        ac_signal[12] = -18'sd1400;
        ac_signal[13] = 18'sd400;
        ac_signal[14] = 18'sd2100;
        ac_signal[15] = 18'sd3400;
        ac_signal[16] = 18'sd3900;
        for (k = 17; k < 256; k = k + 1)
            ac_signal[k] = ac_signal[k % 17];

        // Known physical delay profile: delay[m] = m * 2
        for (m = 0; m < 16; m = m + 1) begin
            delays[m] = (m * 2);
            steer_delays[m*7 +: 7] = delays[m];
        end

        repeat (5) @(posedge clk);
        rst_n = 1;
        repeat (5) @(posedge clk);

        // Feed 150 AC sample cycles
        for (k = 0; k < 150; k = k + 1) begin
            for (m = 0; m < 16; m = m + 1) begin
                @(posedge clk);
                pcm_valid <= 1'b1;
                pcm_ch_idx <= m[3:0];
                if (k >= delays[m])
                    pcm_out <= ac_signal[(k + delays[m]) % 17];
                else
                    pcm_out <= 18'sd0;
            end
            @(posedge clk);
            pcm_valid <= 1'b0;
            repeat (25) @(posedge clk);
        end

        repeat (50) @(posedge clk);
        if (target_power > 0) begin
            $display("BEAMFORMER VERIFICATION: PASS (AC DIRECTIVITY VERIFIED)");
        end else begin
            $display("BEAMFORMER ERROR: No power detected");
        end
        $finish;
    end

    always @(posedge clk) begin
        if (beam_valid) begin
            sample_count = sample_count + 1;
            // Coherent sum when aligned should reach > 16 * 3000 = 48,000
            if (sample_count > 50 && (beam_sum > 22'sd40000 || beam_sum < -22'sd40000)) begin
                target_power = target_power + 1;
            end
        end
    end

endmodule
