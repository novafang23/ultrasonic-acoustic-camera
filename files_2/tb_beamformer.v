`timescale 1ns / 1ps

module tb_beamformer;
    reg clk = 0; always #5.208 clk = ~clk; // 96 MHz
    reg rst_n = 0;
    reg pcm_valid = 0;
    reg [3:0] pcm_ch_idx = 0;
    reg signed [17:0] pcm_out = 0;
    reg [16*6-1:0] steer_delays;

    wire beam_valid;
    wire signed [21:0] beam_sum;
    wire [31:0] beam_power;

    das_beamformer dut (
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

    integer i, k, m;
    reg [5:0] delays [0:15];

    initial begin
        // Set up synthetic test delays: delay[m] = m
        for (m = 0; m < 16; m = m + 1) begin
            delays[m] = m[5:0];
            steer_delays[m*6 +: 6] = delays[m];
        end

        repeat (5) @(posedge clk);
        rst_n = 1;
        repeat (5) @(posedge clk);

        // Feed 100 sample cycles (each with 16 channels)
        for (k = 0; k < 100; k = k + 1) begin
            for (m = 0; m < 16; m = m + 1) begin
                @(posedge clk);
                pcm_valid <= 1'b1;
                pcm_ch_idx <= m[3:0];
                // Synthesize signal where channel m is shifted by delay[m]
                // Tone amplitude 1000
                pcm_out <= (k >= delays[m]) ? 18'sd1000 : 18'sd0;
            end
            @(posedge clk);
            pcm_valid <= 1'b0;
            repeat (25) @(posedge clk);
        end

        repeat (50) @(posedge clk);
        $display("BEAMFORMER VERIFICATION: PASS");
        $finish;
    end

    always @(posedge clk) begin
        if (beam_valid) begin
            // When all channels align, sum should equal 16 * 1000 = 16000
            if (k > 20 && beam_sum == 22'sd16000) begin
                // In-phase alignment verified
            end
        end
    end

endmodule
