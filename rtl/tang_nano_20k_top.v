`timescale 1ns / 1ps

// Board-Level Top Wrapper for Sipeed Tang Nano 20K (GW2AR-LV18QN88C8/I7)
//   - Pin  4 : 27 MHz onboard crystal -> rPLL -> 96.0 MHz clk_96m
//   - Pin 88 : S1 active-HIGH reset button
//   - Pin 87 : S2 active-HIGH mode button (short press = BIST toggle, >1s hold = L/R swap)
//   - Pin 69 : UART TX -> BL616 USB-Serial @ 921,600 baud
//   - Pin 70 : UART RX <- BL616 ('b' toggles BIST, 's' toggles L/R swap, 'r' soft-resets)
//   - Pins 15..20 : Active-LOW LEDs [0]=LOCK, [1]=HB, [2]=TX, [3]=DETECT, [4]=SWAP, [5]=BIST
//   - Pin 77 : PDM_CLK_OUT (4.8 MHz) -> J1.9 on microphone array PCB
//   - Pins 25,26,27,28,29,30,31,48 : PDM_DATA_IN[7:0] <- J1.1..8
//   - Pin 49 : frame_done_dbg scope trigger
module tang_nano_20k_top #(
    parameter CLKS_PER_BIT = 104,
    parameter DELAY_ROM_FILE = "delay_rom.hex"
)(
    input  wire       clk_27m,
    input  wire       btn_rst,
    input  wire       btn_mode,
    input  wire       uart_rx,
    output wire       uart_tx,
    output wire       pdm_clk_out,
    input  wire [7:0] pdm_data_in,
    output wire       frame_done_dbg,
    output wire [5:0] led
);

    localparam [15:0] DETECT_THRESH_LOG2 = 16'd12288; // ~33 dB above 1-LSB power floor

    wire clk_96m;
    wire pll_lock;

    tang_nano_20k_pll u_pll (
        .clk_27m  (clk_27m),
        .clk_96m  (clk_96m),
        .pll_lock (pll_lock)
    );

    // 2-FF reset synchronizer bridge (pure async assert on PLL unlock; sync S1 btn_rst & UART soft_rst_req)
    (* ASYNC_REG = "TRUE" *) reg [1:0] rst_btn_sync;
    reg [1:0] rst_sync;
    reg       soft_rst_req;
    wire      async_rst_n = pll_lock;

    always @(posedge clk_96m or negedge async_rst_n) begin
        if (!async_rst_n)
            rst_sync <= 2'b00;
        else if (soft_rst_req)
            rst_sync <= 2'b00;
        else if (rst_btn_sync[1])
            rst_sync <= 2'b00;
        else
            rst_sync <= {rst_sync[0], 1'b1};
    end
    wire rst_n = rst_sync[1];

    // Debounced S2 button (short press toggles BIST, hold >= 1 s toggles L/R swap)
    reg [1:0]  btn_sync;
    reg        btn_prev;
    reg [26:0] btn_hold_cnt;
    reg        btn_long_fired;
    reg        bist_en;
    reg        swap_lr_en;

    // Minimal 8N1 UART RX command decoder ('b' = BIST, 's' = swap_lr, 'r' = soft reset)
    reg [1:0]  urx_sync;
    reg [1:0]  urx_state;
    reg [15:0] urx_cnt;
    reg [2:0]  urx_bit;
    reg [7:0]  urx_shift;
    reg        urx_valid;

    localparam [1:0] URX_IDLE  = 2'd0,
                     URX_START = 2'd1,
                     URX_DATA  = 2'd2,
                     URX_STOP  = 2'd3;

    always @(posedge clk_96m or negedge pll_lock) begin
        if (!pll_lock) begin
            rst_btn_sync   <= 2'b00;
            btn_sync       <= 2'b00;
            btn_prev       <= 1'b0;
            btn_hold_cnt   <= 27'd0;
            btn_long_fired <= 1'b0;
            bist_en        <= 1'b0;
            swap_lr_en     <= 1'b0;
            soft_rst_req   <= 1'b0;
            urx_sync       <= 2'b11;
            urx_state      <= URX_IDLE;
            urx_cnt        <= 16'd0;
            urx_bit        <= 3'd0;
            urx_shift      <= 8'd0;
            urx_valid      <= 1'b0;
        end else begin
            soft_rst_req <= 1'b0;
            urx_valid    <= 1'b0;

            rst_btn_sync <= {rst_btn_sync[0], btn_rst};
            btn_sync     <= {btn_sync[0], btn_mode};
            btn_prev <= btn_sync[1];

            if (btn_sync[1]) begin
                if (btn_hold_cnt < 27'd96_000_000)
                    btn_hold_cnt <= btn_hold_cnt + 27'd1;
                else if (!btn_long_fired) begin
                    swap_lr_en     <= ~swap_lr_en;
                    btn_long_fired <= 1'b1;
                end
            end else begin
                if (btn_prev && !btn_long_fired && btn_hold_cnt > 27'd1_920_000)
                    bist_en <= ~bist_en;
                btn_hold_cnt   <= 27'd0;
                btn_long_fired <= 1'b0;
            end

            urx_sync <= {urx_sync[0], uart_rx};
            case (urx_state)
                URX_IDLE: begin
                    if (!urx_sync[1]) begin
                        urx_cnt   <= 16'd0;
                        urx_state <= URX_START;
                    end
                end
                URX_START: begin
                    if (urx_cnt == (CLKS_PER_BIT / 2) - 1) begin
                        urx_cnt   <= 16'd0;
                        urx_bit   <= 3'd0;
                        urx_state <= urx_sync[1] ? URX_IDLE : URX_DATA;
                    end else begin
                        urx_cnt <= urx_cnt + 16'd1;
                    end
                end
                URX_DATA: begin
                    if (urx_cnt == CLKS_PER_BIT - 1) begin
                        urx_cnt   <= 16'd0;
                        urx_shift <= {urx_sync[1], urx_shift[7:1]};
                        if (urx_bit == 3'd7)
                            urx_state <= URX_STOP;
                        else
                            urx_bit <= urx_bit + 3'd1;
                    end else begin
                        urx_cnt <= urx_cnt + 16'd1;
                    end
                end
                URX_STOP: begin
                    if (urx_cnt == CLKS_PER_BIT - 1) begin
                        urx_valid <= urx_sync[1];
                        urx_state <= URX_IDLE;
                    end else begin
                        urx_cnt <= urx_cnt + 16'd1;
                    end
                end
                default: urx_state <= URX_IDLE;
            endcase

            if (urx_valid) begin
                case (urx_shift)
                    8'h62, 8'h42: bist_en      <= ~bist_en;    // 'b' / 'B'
                    8'h73, 8'h53: swap_lr_en   <= ~swap_lr_en; // 's' / 'S'
                    8'h72, 8'h52: soft_rst_req <= 1'b1;        // 'r' / 'R'
                    default: ;
                endcase
            end
        end
    end

    wire        tx_busy;
    wire        frame_done;
    wire [15:0] peak_energy;

    acoustic_camera_top #(
        .ENABLE_CIC_COMP (1),
        .SWAP_LR         (1),
        .SAMPLE_TAP      (11),
        .INTEGRATE_LOG2  (7),
        .WARMUP_SAMPLES  (128),
        .CLKS_PER_BIT    (CLKS_PER_BIT),
        .DELAY_ROM_FILE  (DELAY_ROM_FILE)
    ) u_core (
        .clk_96m         (clk_96m),
        .rst_n           (rst_n),
        .swap_lr_en      (swap_lr_en),
        .bist_en         (bist_en),
        .pdm_clk_out     (pdm_clk_out),
        .pdm_data_in     (pdm_data_in),
        .uart_tx         (uart_tx),
        .tx_busy_dbg     (tx_busy),
        .frame_done_dbg  (frame_done),
        .peak_energy_dbg (peak_energy)
    );

    // Frame heartbeat LED divider
    reg [5:0] frame_hb_cnt;
    always @(posedge clk_96m or negedge rst_n) begin
        if (!rst_n)
            frame_hb_cnt <= 6'd0;
        else if (frame_done)
            frame_hb_cnt <= frame_hb_cnt + 6'd1;
    end

    assign frame_done_dbg = frame_done;

    // Tang Nano 20K LEDs are active-LOW
    assign led[0] = ~pll_lock;
    assign led[1] = ~frame_hb_cnt[4];
    assign led[2] = ~tx_busy;
    assign led[3] = ~(peak_energy >= DETECT_THRESH_LOG2);
    assign led[4] = ~swap_lr_en;
    assign led[5] = ~bist_en;

endmodule
