`timescale 1ns / 1ps

module tb_system_e2e;
    localparam NB = 20000;

    reg clk = 0;
    always #5.2083 clk = ~clk; // 96 MHz

    reg rst_n = 0;
    wire pdm_clk_out;
    wire uart_tx;
    wire frame_done_dbg;

    reg [15:0] bits_mem [0:NB-1];
    reg [15:0] cur_word = 16'd0;
    integer    bit_ptr  = 0;

    always @(posedge pdm_clk_out) begin
        if (rst_n) begin
            if (bit_ptr < NB) begin
                cur_word <= bits_mem[bit_ptr];
                bit_ptr  <= bit_ptr + 1;
            end else begin
                cur_word <= 16'd0;
            end
        end
    end

    wire [7:0] pdm_data_in;
    genvar gi;
    generate
        for (gi = 0; gi < 8; gi = gi + 1) begin : gen_ddr
            assign pdm_data_in[gi] = pdm_clk_out ? cur_word[2*gi] : cur_word[2*gi + 1];
        end
    endgenerate

    localparam CLKS_PER_BIT = 4;

    acoustic_camera_top #(
        .ENABLE_CIC_COMP (1),
        .DWELL_LOG2      (5),   // 32 samples/pixel -> 2048 decimated samples per 64-pixel frame
        .WARMUP_SAMPLES  (160), // 160 samples -> 1280 PDM bits warmup
        .POWER_SHIFT     (10),
        .CLKS_PER_BIT    (CLKS_PER_BIT),
        .DELAY_ROM_FILE  ("delay_rom.hex")
    ) dut (
        .clk_96m        (clk),
        .rst_n          (rst_n),
        .pdm_clk_out    (pdm_clk_out),
        .pdm_data_in    (pdm_data_in),
        .uart_tx        (uart_tx),
        .frame_done_dbg (frame_done_dbg)
    );

    integer rx_fd;
    integer rx_count = 0;
    integer b;
    reg [7:0] rx_byte;

    // 8N1 UART Receiver decoding uart_tx bit-by-bit
    initial begin : uart_rx_proc
        rx_fd = $fopen("e2e_uart_rx.hex", "w");
        @(posedge rst_n);
        while (rx_count < 136) begin
            @(negedge uart_tx);
            // Sample mid-start bit
            repeat (CLKS_PER_BIT / 2) @(posedge clk);
            if (uart_tx === 1'b0) begin
                for (b = 0; b < 8; b = b + 1) begin
                    repeat (CLKS_PER_BIT) @(posedge clk);
                    rx_byte[b] = uart_tx;
                end
                repeat (CLKS_PER_BIT) @(posedge clk); // Stop bit
                $fdisplay(rx_fd, "%02x", rx_byte);
                rx_count = rx_count + 1;
            end
        end
        $fclose(rx_fd);
        $display("E2E_UART_RX_BYTES=%0d", rx_count);
        $display("E2E_RESULT=PASS");
        $finish;
    end

    initial begin : main_ctrl
        $readmemh("e2e_pdm16.hex", bits_mem);
        repeat (10) @(posedge clk);
        rst_n = 1'b1;

        // Timeout guard (NB * 20 cycles + UART TX + margin)
        repeat (450000) @(posedge clk);
        $display("E2E_TIMEOUT rx_count=%0d", rx_count);
        $fclose(rx_fd);
        $finish;
    end
endmodule
