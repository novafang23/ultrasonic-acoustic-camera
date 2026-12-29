# Automated Gowin EDA (gw_sh) synthesis, PnR, STA, and bitstream build script
# Usage: gw_sh build_gowin.tcl

set_device -name GW2AR-18C GW2AR-LV18QN88C8/I7

add_file ../../rtl/tang_nano_20k_top.v
add_file ../../rtl/tang_nano_20k_pll.v
add_file ../../rtl/acoustic_camera_top.v
add_file ../../rtl/pdm_rx.v
add_file ../../rtl/synth_pdm_bist.v
add_file ../../rtl/pdm_chain_frontend.v
add_file ../../rtl/cic_compensator.v
add_file ../../rtl/biquad_state_ram.v
add_file ../../rtl/snapshot_beamformer.v
add_file ../../rtl/uart_frame_tx.v
add_file acoustic_camera.cst
add_file acoustic_camera.sdc

set_option -verilog_std sysv2017
set_option -top_module tang_nano_20k_top
set_option -output_base_name acoustic_camera_tn20k
set_option -use_sspi_as_gpio 1
set_option -use_mspi_as_gpio 1
set_option -use_ready_as_gpio 1
set_option -use_done_as_gpio 1
set_option -place_option 1
set_option -route_option 1

# Ensure delay_rom.hex is present in cwd so $readmemh resolves during Gowin synthesis
# (Run from fpga/tang_nano_20k/: gw_sh build_gowin.tcl)
file copy -force ../../rtl/delay_rom.hex ./delay_rom.hex

run all
