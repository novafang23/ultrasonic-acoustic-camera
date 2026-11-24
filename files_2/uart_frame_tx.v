`timescale 1ns / 1ps

// Ping-Pong Buffered Binary Packetizer + 8N1 UART Transmitter
// Packet format (136 bytes, matches host/uart_stream_rx.py):
//   [0..3]   Header: 0xAA 0x55 0xAA 0x55
//   [4..5]   frame_id (uint16 LE)
//   [6..7]   checksum = sum(payload_bytes) & 0xFFFF (uint16 LE)
//   [8..135] 64 pixels x uint16 LE
module uart_frame_tx #(
    parameter CLKS_PER_BIT = 104 // 96 MHz / 921,600 baud = 104.17
)(
    input  wire        clk_96m,
    input  wire        rst_n,
    input  wire        pixel_valid,
    input  wire [5:0]  pixel_idx,
    input  wire [15:0] pixel_energy,
    input  wire        frame_done,
    input  wire [15:0] frame_id,
    output reg         uart_tx,
    output wire        tx_busy
);

    localparam [1:0] ST_IDLE = 2'd0,
                     ST_LOAD = 2'd1,
                     ST_SEND = 2'd2;

    // 128 x 16-bit ping-pong buffer (two banks of 64 pixels)
    (* ram_style = "distributed" *)
    reg [15:0] frame_mem [0:127];

    integer init_i;
    initial begin
        for (init_i = 0; init_i < 128; init_i = init_i + 1)
            frame_mem[init_i] = 16'd0;
    end

    reg        wr_bank;
    reg        tx_bank;
    reg [15:0] wr_checksum;
    reg [15:0] tx_frame_id;
    reg [15:0] tx_checksum;

    reg [1:0]  tx_state;
    reg [7:0]  tx_byte_idx;
    reg [9:0]  tx_shift;
    reg [3:0]  bit_idx;
    reg [15:0] baud_cnt;

    assign tx_busy = (tx_state != ST_IDLE);

    wire [15:0] byte_add = {8'd0, pixel_energy[7:0]} + {8'd0, pixel_energy[15:8]};
    wire [15:0] next_wr_checksum = (pixel_idx == 6'd0) ? byte_add : (wr_checksum + byte_add);

    wire [7:0]  payload_offset = tx_byte_idx - 8'd8;
    wire [5:0]  rd_pix_idx     = payload_offset[6:1];
    wire [15:0] rd_pix_word    = frame_mem[{tx_bank, rd_pix_idx}];
    reg  [7:0]  cur_tx_byte;

    always @(*) begin
        case (tx_byte_idx)
            8'd0: cur_tx_byte = 8'hAA;
            8'd1: cur_tx_byte = 8'h55;
            8'd2: cur_tx_byte = 8'hAA;
            8'd3: cur_tx_byte = 8'h55;
            8'd4: cur_tx_byte = tx_frame_id[7:0];
            8'd5: cur_tx_byte = tx_frame_id[15:8];
            8'd6: cur_tx_byte = tx_checksum[7:0];
            8'd7: cur_tx_byte = tx_checksum[15:8];
            default: cur_tx_byte = payload_offset[0] ? rd_pix_word[15:8] : rd_pix_word[7:0];
        endcase
    end

    always @(posedge clk_96m or negedge rst_n) begin
        if (!rst_n) begin
            wr_bank     <= 1'b0;
            tx_bank     <= 1'b0;
            wr_checksum <= 16'd0;
            tx_frame_id <= 16'd0;
            tx_checksum <= 16'd0;
            tx_state    <= ST_IDLE;
            tx_byte_idx <= 8'd0;
            tx_shift    <= 10'h3FF;
            bit_idx     <= 4'd0;
            baud_cnt    <= 16'd0;
            uart_tx     <= 1'b1;
        end else begin
            if (pixel_valid) begin
                frame_mem[{wr_bank, pixel_idx}] <= pixel_energy;
                wr_checksum                     <= next_wr_checksum;
            end

            if (frame_done && (tx_state == ST_IDLE)) begin
                tx_bank     <= wr_bank;
                wr_bank     <= ~wr_bank;
                tx_frame_id <= frame_id;
                tx_checksum <= pixel_valid ? next_wr_checksum : wr_checksum;
                tx_byte_idx <= 8'd0;
                tx_state    <= ST_LOAD;
            end

            case (tx_state)
                ST_IDLE: begin
                    uart_tx <= 1'b1;
                end

                ST_LOAD: begin
                    tx_shift <= {1'b1, cur_tx_byte, 1'b0}; // Stop(1), Data[7:0], Start(0)
                    bit_idx  <= 4'd0;
                    baud_cnt <= 16'd0;
                    tx_state <= ST_SEND;
                end

                ST_SEND: begin
                    uart_tx <= tx_shift[0];
                    if (baud_cnt == CLKS_PER_BIT - 1) begin
                        baud_cnt <= 16'd0;
                        if (bit_idx == 4'd9) begin
                            if (tx_byte_idx == 8'd135) begin
                                tx_state <= ST_IDLE;
                            end else begin
                                tx_byte_idx <= tx_byte_idx + 8'd1;
                                tx_state    <= ST_LOAD;
                            end
                        end else begin
                            bit_idx  <= bit_idx + 4'd1;
                            tx_shift <= {1'b1, tx_shift[9:1]};
                        end
                    end else begin
                        baud_cnt <= baud_cnt + 16'd1;
                    end
                end

                default: tx_state <= ST_IDLE;
            endcase
        end
    end

endmodule
