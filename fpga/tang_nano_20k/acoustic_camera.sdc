// Timing Constraints for Sipeed Tang Nano 20K (Gowin GW2AR-LV18QN88C8/I7)

// Primary 27.000 MHz crystal oscillator input (Pin 4)
create_clock -name clk_27m -period 37.037 -waveform {0 18.518} [get_ports {clk_27m}]

// Generated 96.000 MHz system clock from Gowin rPLL (27 * 32 / 9)
create_generated_clock -name clk_96m -source [get_ports {clk_27m}] -multiply_by 32 -divide_by 9 [get_nets {clk_96m}]

// External 4.800 MHz PDM clock output (divide by 20 from clk_96m)
create_generated_clock -name pdm_clk -source [get_nets {clk_96m}] -divide_by 20 [get_ports {pdm_clk_out}]

// Asynchronous human-interface / debug / UART I/O (2-FF synchronized in RTL)
set_false_path -from [get_ports {btn_rst btn_mode uart_rx pdm_data_in[*]}]
set_false_path -to   [get_ports {uart_tx frame_done_dbg led[*]}]
