`timescale 1ns / 1ps

// Ping-Pong Buffered Binary Packetizer + 8N1 UART Transmitter (Protocol v2)
// Packet format: 252 bytes, 921,600 baud 8N1 (CLKS_PER_BIT=104 @ 96.0 MHz)
//   [0..3]    Header: 0xAA 0x55 0xAA 0x55
//   [4]       Format version: 0x2B (v2, 11x11 Mitchell log2-dB)
//   [5]       Flags: {5'b0, bist_mode, swap_lr, cic_comp_en}
//   [6..7]    frame_id (uint16 LE)
//   [8..249]  121 pixels x uint16 LE (row-major 11x11)
//   [250..251] CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF) over bytes [4..249] (uint16 LE)
module uart_frame_tx #(
    parameter NUM_PIXELS   = 121,
    parameter CLKS_PER_BIT = 104
)(
    input  wire        clk_96m,
    input  wire        rst_n,
    input  wire        pixel_valid,
    input  wire [6:0]  pixel_idx,
    input  wire [15:0] pixel_energy,
    input  wire        frame_done,
    input  wire [15:0] frame_id,
    input  wire [7:0]  flags_byte,
    output reg         uart_tx,
    output wire        tx_busy
);

    localparam [7:0] FORMAT_V2       = 8'h2B;
    localparam integer PAYLOAD_BYTES = NUM_PIXELS * 2;           // 242
    localparam integer CRC_LO_IDX    = 8 + PAYLOAD_BYTES;        // 250
    localparam integer CRC_HI_IDX    = CRC_LO_IDX + 1;           // 251

    localparam [1:0] ST_IDLE = 2'd0,
                     ST_WAIT = 2'd1,
                     ST_LOAD = 2'd2,
                     ST_SEND = 2'd3;

    // 256 x 16-bit synchronous simple dual-port BSRAM ping-pong buffer (1x 18 Kb BSRAM).
    // Kept in a reset-free clocked block with registered read so both Gowin EDA and
    // Yosys/Apicula infer hard BSRAM instead of 3,900+ FFs and 15k MUXes.
    (* ram_style = "block" *)
    reg [15:0] frame_mem [0:255];

    reg        wr_bank;
    reg        tx_bank;
    reg [15:0] tx_frame_id;
    reg [7:0]  tx_flags;
    reg [15:0] crc_reg;

    reg [1:0]  tx_state;
    reg [7:0]  tx_byte_idx;
    reg [9:0]  tx_shift;
    reg [3:0]  bit_idx;
    reg [15:0] baud_cnt;

    assign tx_busy = (tx_state != ST_IDLE);

    // Byte-wise CRC-16/CCITT-FALSE update function
    function [15:0] crc16_step;
        input [15:0] crc_in;
        input [7:0]  data_b;
        reg [15:0] c;
        integer k;
        begin
            c = crc_in ^ {data_b, 8'h00};
            for (k = 0; k < 8; k = k + 1) begin
                if (c[15])
                    c = (c << 1) ^ 16'h1021;
                else
                    c = (c << 1);
            end
            crc16_step = c;
        end
    endfunction

    wire [7:0]  payload_offset = tx_byte_idx - 8'd8;
    wire [6:0]  rd_pix_idx     = payload_offset[7:1];
    wire [7:0]  mem_wr_addr    = {wr_bank, pixel_idx};
    wire [7:0]  mem_rd_addr    = {tx_bank, rd_pix_idx};
    reg  [15:0] rd_pix_word;

    // Reset-free synchronous simple dual-port BSRAM inference block
    always @(posedge clk_96m) begin
        if (pixel_valid)
            frame_mem[mem_wr_addr] <= pixel_energy;
        rd_pix_word <= frame_mem[mem_rd_addr];
    end

    reg [7:0] cur_tx_byte;

    always @(*) begin
        cur_tx_byte = 8'h00;
        case (tx_byte_idx)
            8'd0: cur_tx_byte = 8'hAA;
            8'd1: cur_tx_byte = 8'h55;
            8'd2: cur_tx_byte = 8'hAA;
            8'd3: cur_tx_byte = 8'h55;
            8'd4: cur_tx_byte = FORMAT_V2;
            8'd5: cur_tx_byte = tx_flags;
            8'd6: cur_tx_byte = tx_frame_id[7:0];
            8'd7: cur_tx_byte = tx_frame_id[15:8];
            default: begin
                if (tx_byte_idx == CRC_LO_IDX[7:0])
                    cur_tx_byte = crc_reg[7:0];
                else if (tx_byte_idx == CRC_HI_IDX[7:0])
                    cur_tx_byte = crc_reg[15:8];
                else
                    cur_tx_byte = payload_offset[0] ? rd_pix_word[15:8] : rd_pix_word[7:0];
            end
        endcase
    end

    wire [15:0] crc_next = crc16_step(crc_reg, tx_shift[8:1]);

    always @(posedge clk_96m) begin
        if (!rst_n) begin
            wr_bank     <= 1'b0;
            tx_bank     <= 1'b0;
            tx_frame_id <= 16'd0;
            tx_flags    <= 8'd0;
            crc_reg     <= 16'hFFFF;
            tx_state    <= ST_IDLE;
            tx_byte_idx <= 8'd0;
            tx_shift    <= 10'h3FF;
            bit_idx     <= 4'd0;
            baud_cnt    <= 16'd0;
            uart_tx     <= 1'b1;
        end else begin
            if (frame_done && (tx_state == ST_IDLE)) begin
                tx_bank     <= wr_bank;
                wr_bank     <= ~wr_bank;
                tx_frame_id <= frame_id;
                tx_flags    <= flags_byte;
                crc_reg     <= 16'hFFFF;
                tx_byte_idx <= 8'd0;
                tx_state    <= ST_WAIT;
            end

            case (tx_state)
                ST_IDLE: begin
                    uart_tx <= 1'b1;
                end

                ST_WAIT: begin
                    // 1-cycle synchronous BSRAM read latency before latching cur_tx_byte
                    tx_state <= ST_LOAD;
                end

                ST_LOAD: begin
                    tx_shift <= {1'b1, cur_tx_byte, 1'b0}; // Stop(1), Data[7:0], Start(0)
                    bit_idx  <= 4'd0;
                    baud_cnt <= 16'd0;
                    tx_state <= ST_SEND;
                end

                ST_SEND: begin
                    uart_tx <= tx_shift[0];
                    // Compute CRC-16 from registered tx_shift[8:1] on cycle 0 (breaks BSRAM->CRC path)
                    if (bit_idx == 4'd0 && baud_cnt == 16'd0 &&
                        tx_byte_idx >= 8'd4 && tx_byte_idx < CRC_LO_IDX[7:0])
                        crc_reg <= crc_next;
                    if (baud_cnt == CLKS_PER_BIT - 1) begin
                        baud_cnt <= 16'd0;
                        if (bit_idx == 4'd9) begin
                            if (tx_byte_idx == CRC_HI_IDX[7:0]) begin
                                tx_state <= ST_IDLE;
                            end else begin
                                tx_byte_idx <= tx_byte_idx + 8'd1;
                                tx_state    <= ST_WAIT;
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
