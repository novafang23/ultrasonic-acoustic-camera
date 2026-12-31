`timescale 1ns / 1ps

// End-to-End Hardware Testbench: 8-Wire DDR PDM -> Front-End -> Snapshot 11x11 -> CRC-16 UART v2
module tb_system_e2e;
    localparam NB = 16000;
    localparam CLKS_PER_BIT = 4;
    localparam FRAME_BYTES = 252;

    reg clk = 1'b0;
    always #5.2083 clk = ~clk; // 96.0 MHz

    reg rst_n = 1'b0;
    wire pdm_clk_out;
    wire uart_tx;
    wire tx_busy_dbg;
    wire frame_done_dbg;
    wire [15:0] peak_energy_dbg;

    reg [15:0] bits_mem [0:NB-1];
    reg [15:0] cur_word = 16'd0;
    integer bit_ptr = 0;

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

    // Knowles SPH0641LU4H-1 Rev B datasheet polarity:
    //   SELECT=VDD (odd channels 2*gi+1) drives on RISING edge (valid while pdm_clk_out == 1)
    //   SELECT=GND (even channels 2*gi)  drives on FALLING edge (valid while pdm_clk_out == 0)
    wire [7:0] pdm_data_in;
    genvar gi;
    generate
        for (gi = 0; gi < 8; gi = gi + 1) begin : gen_ddr
            assign pdm_data_in[gi] = pdm_clk_out ? cur_word[2*gi + 1] : cur_word[2*gi];
        end
    endgenerate

    acoustic_camera_top #(
        .ENABLE_CIC_COMP (1),
        .SWAP_LR         (1),
        .SAMPLE_TAP      (11),
        .INTEGRATE_LOG2  (5),
        .WARMUP_SAMPLES  (128),
        .CLKS_PER_BIT    (CLKS_PER_BIT),
        .DELAY_ROM_FILE  ("delay_rom.hex")
    ) dut (
        .clk_96m         (clk),
        .rst_n           (rst_n),
        .swap_lr_en      (1'b0),
        .bist_en         (1'b0),
        .pdm_clk_out     (pdm_clk_out),
        .pdm_data_in     (pdm_data_in),
        .uart_tx         (uart_tx),
        .tx_busy_dbg     (tx_busy_dbg),
        .frame_done_dbg  (frame_done_dbg),
        .peak_energy_dbg (peak_energy_dbg)
    );

    integer rx_fd, rx_count = 0, b;
    reg [7:0] rx_byte;

    initial begin : uart_rx_proc
        rx_fd = $fopen("e2e_uart_rx.hex", "w");
        @(posedge rst_n);
        while (rx_count < FRAME_BYTES) begin
            @(negedge uart_tx);
            repeat (CLKS_PER_BIT / 2) @(posedge clk);
            if (uart_tx === 1'b0) begin
                for (b = 0; b < 8; b = b + 1) begin
                    repeat (CLKS_PER_BIT) @(posedge clk);
                    rx_byte[b] = uart_tx;
                end
                repeat (CLKS_PER_BIT) @(posedge clk);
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
        repeat (600000) @(posedge clk);
        $display("E2E_TIMEOUT rx_count=%0d", rx_count);
        $fclose(rx_fd);
        $finish;
    end
endmodule
