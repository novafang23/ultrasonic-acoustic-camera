# Tang Nano 20K (GW2AR-LV18QN88C8/I7) Build Makefile
# Supports both commercial Gowin EDA (gw_sh) and open-source Apicula/Yosys toolchain.

TOP      := tang_nano_20k_top
DEVICE   := GW2AR-LV18QN88C8/I7
FAMILY   := GW2A-18C
CST      := acoustic_camera.cst
ROM      := ../../rtl/delay_rom.hex

RTL := ../../rtl/tang_nano_20k_top.v \
       ../../rtl/tang_nano_20k_pll.v \
       ../../rtl/acoustic_camera_top.v \
       ../../rtl/pdm_rx.v \
       ../../rtl/synth_pdm_bist.v \
       ../../rtl/pdm_chain_frontend.v \
       ../../rtl/cic_compensator.v \
       ../../rtl/biquad_state_ram.v \
       ../../rtl/snapshot_beamformer.v \
       ../../rtl/uart_frame_tx.v

.PHONY: all rom gowin oss flash-gowin flash-oss clean

all: gowin

rom:
	python3 ../../dsp/beamformer_model.py

gowin: rom
	gw_sh build_gowin.tcl

flash-gowin:
	openFPGALoader -b tangnano20k -f impl/pnr/acoustic_camera_tn20k.fs

oss: rom
	mkdir -p impl
	cp $(ROM) ./delay_rom.hex
	cp $(ROM) impl/delay_rom.hex
	yosys -p "read_verilog $(RTL); synth_gowin -top $(TOP) -json impl/$(TOP).json"
	nextpnr-himbaechel --json impl/$(TOP).json --write impl/$(TOP)_pnr.json \
		--device $(DEVICE) --vopt family=$(FAMILY) --vopt cst=$(CST) \
		--pre-pack oss_constraints.py --freq 96
	gowin_pack -d $(FAMILY) --sspi_as_gpio --mspi_as_gpio --ready_as_gpio --done_as_gpio \
		-o impl/acoustic_camera_tn20k.fs impl/$(TOP)_pnr.json

flash-oss:
	openFPGALoader -b tangnano20k -f impl/acoustic_camera_tn20k.fs

clean:
	rm -rf impl ./delay_rom.hex
