`timescale 1ns / 1ps

// Standalone Hardware BIST Ultrasonic PDM Source Generator
// Synthesizes 16 channels of 1st-order sigma-delta 35 kHz ultrasonic PDM @ 4.8 MHz
// coming from an orbiting target so the Tang Nano 20K streams a live moving hotspot
// over USB-UART even before attaching the external microphone array PCB.
module synth_pdm_bist (
    input  wire        clk_96m,
    input  wire        rst_n,
    input  wire        enable,
    input  wire        pdm_tick,       // 4.8 MHz strobe from pdm_rx
    output reg  [15:0] bist_pdm_bits
);

    // 35 kHz phase increment @ 4.8 MHz: round(35000 / 4800000 * 65536) = 478
    localparam [15:0] PHASE_INC_35K = 16'd478;

    reg [15:0] base_phase;
    reg [22:0] orbit_cnt;
    reg [1:0]  pose_idx;

    // Coarse 16-channel quarter-wave sine LUT (signed -100..+100)
    function signed [7:0] sin16;
        input [3:0] idx;
        begin
            case (idx)
                4'd0:  sin16 =   8'sd0;
                4'd1:  sin16 =   8'sd38;
                4'd2:  sin16 =   8'sd71;
                4'd3:  sin16 =   8'sd92;
                4'd4:  sin16 =   8'sd100;
                4'd5:  sin16 =   8'sd92;
                4'd6:  sin16 =   8'sd71;
                4'd7:  sin16 =   8'sd38;
                4'd8:  sin16 =   8'sd0;
                4'd9:  sin16 =  -8'sd38;
                4'd10: sin16 =  -8'sd71;
                4'd11: sin16 =  -8'sd92;
                4'd12: sin16 =  -8'sd100;
                4'd13: sin16 =  -8'sd92;
                4'd14: sin16 =  -8'sd71;
                4'd15: sin16 =  -8'sd38;
                default: sin16 = 8'sd0;
            endcase
        end
    endfunction

    // Precomputed 35 kHz phase offsets (0..15) for 4 cardinal test poses @ (0,0), (+12,0), (0,+12), (-12,0)
    function [3:0] mic_phase_off;
        input [1:0] pose;
        input [3:0] mic;
        begin
            case (pose)
                2'd0: mic_phase_off = 4'd0; // On-axis (0, 0)
                2'd1: begin // +theta (+12 deg, 0 deg) for Vogel spiral
                    case (mic)
                        4'd0: mic_phase_off = 4'd14; 4'd1: mic_phase_off = 4'd0;
                        4'd2: mic_phase_off = 4'd11; 4'd3: mic_phase_off = 4'd9;
                        4'd4: mic_phase_off = 4'd6;  4'd5: mic_phase_off = 4'd2;
                        4'd6: mic_phase_off = 4'd14; 4'd7: mic_phase_off = 4'd10;
                        4'd8: mic_phase_off = 4'd11; 4'd9: mic_phase_off = 4'd11;
                        4'd10: mic_phase_off = 4'd15; 4'd11: mic_phase_off = 4'd1;
                        4'd12: mic_phase_off = 4'd7;  4'd13: mic_phase_off = 4'd11;
                        4'd14: mic_phase_off = 4'd10; 4'd15: mic_phase_off = 4'd15;
                        default: mic_phase_off = 4'd0;
                    endcase
                end
                2'd2: begin // +phi (0 deg, +12 deg) for Vogel spiral
                    case (mic)
                        4'd0: mic_phase_off = 4'd4;  4'd1: mic_phase_off = 4'd8;
                        4'd2: mic_phase_off = 4'd12; 4'd3: mic_phase_off = 4'd0;
                        4'd4: mic_phase_off = 4'd12; 4'd5: mic_phase_off = 4'd14;
                        4'd6: mic_phase_off = 4'd10; 4'd7: mic_phase_off = 4'd8;
                        4'd8: mic_phase_off = 4'd2;  4'd9: mic_phase_off = 4'd13;
                        4'd10: mic_phase_off = 4'd14; 4'd11: mic_phase_off = 4'd10;
                        4'd12: mic_phase_off = 4'd11; 4'd13: mic_phase_off = 4'd9;
                        4'd14: mic_phase_off = 4'd14; 4'd15: mic_phase_off = 4'd15;
                        default: mic_phase_off = 4'd0;
                    endcase
                end
                default: begin // -theta (-12 deg, 0 deg) for Vogel spiral
                    case (mic)
                        4'd0: mic_phase_off = 4'd12; 4'd1: mic_phase_off = 4'd10;
                        4'd2: mic_phase_off = 4'd15; 4'd3: mic_phase_off = 4'd2;
                        4'd4: mic_phase_off = 4'd4;  4'd5: mic_phase_off = 4'd8;
                        4'd6: mic_phase_off = 4'd12; 4'd7: mic_phase_off = 4'd0;
                        4'd8: mic_phase_off = 4'd15; 4'd9: mic_phase_off = 4'd0;
                        4'd10: mic_phase_off = 4'd11; 4'd11: mic_phase_off = 4'd10;
                        4'd12: mic_phase_off = 4'd4;  4'd13: mic_phase_off = 4'd15;
                        4'd14: mic_phase_off = 4'd0;  4'd15: mic_phase_off = 4'd12;
                        default: mic_phase_off = 4'd0;
                    endcase
                end
            endcase
        end
    endfunction

    reg signed [9:0] acc [0:15];

    always @(posedge clk_96m or negedge rst_n) begin
        if (!rst_n) begin
            base_phase <= 16'd0;
            orbit_cnt  <= 23'd0;
            pose_idx   <= 2'd0;
        end else if (enable && pdm_tick) begin
            base_phase <= base_phase + PHASE_INC_35K;
            if (orbit_cnt == 23'd4_800_000) begin
                orbit_cnt <= 23'd0;
                pose_idx  <= pose_idx + 2'd1;
            end else begin
                orbit_cnt <= orbit_cnt + 23'd1;
            end
        end
    end

    genvar g;
    generate
        for (g = 0; g < 16; g = g + 1) begin : gen_bist_ch
            wire [3:0]        p_idx_w    = base_phase[15:12] + mic_phase_off(pose_idx, g[3:0]);
            wire signed [7:0] sample_v_w = sin16(p_idx_w);
            wire              bit_out_w  = (acc[g] >= 10'sd0);

            always @(posedge clk_96m or negedge rst_n) begin
                if (!rst_n) begin
                    bist_pdm_bits[g] <= 1'b0;
                    acc[g]           <= 10'sd0;
                end else if (enable && pdm_tick) begin
                    bist_pdm_bits[g] <= bit_out_w;
                    acc[g]           <= acc[g] + {{2{sample_v_w[7]}}, sample_v_w}
                                      + (bit_out_w ? -10'sd256 : 10'sd256);
                end
            end
        end
    endgenerate

endmodule
