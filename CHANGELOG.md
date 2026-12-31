# Changelog

All notable changes to the Ultrasonic Acoustic Camera (`PDM_MICROPHONE`) project are documented in this file.

## [2.0.0] - 2027-01-01

### Hardware & 4-Layer PCB (Rev 2.0)
- Upgraded from legacy 2-layer uniform circular array (UCA) to a deterministic **4-layer JLCPCB `JLC04081H-3313`** (`0.8 mm` FR4, ENIG, `90 × 99 mm` promo tier) **16-element Vogel Golden-Angle Spiral** (`R ∈ [22.0, 37.5] mm`) with Ø `32 mm` central optical cutout and Ø `0.65 mm` bottom-port MEMS acoustic ports.
- Added quad clock buffer (`SN74LVC125APWR`) with `33 Ω` series-terminated quadrant clock trees (`PDM_CLK_A..D`), `3× SRV05-4` ESD arrays, per-mic `100 nF` decoupling (`<= 3.0 mm`), and unbroken `In1.Cu` / `B.Cu` ground planes (`0` KiCad ERC/DRC/parity/unconnected errors; `97.0 / 100` FCC Class B EMC score).
- Exported turnkey JLCPCB fabrication package in `pcb/fab/` (`100%` LCSC & MPN populated BOM, 4-layer Gerbers + drills, CPL, and 3D renders).
- Hardened `pcb/rebuild_pcb.py`: dynamic `kicad-cli`/footprint path resolution, strict `check=True` + non-empty Gerber validation, removed unused router helpers, and documented `F.Cu` (~`45 Ω` microstrip) / `In2.Cu` (~`43 Ω` offset stripline) impedance and Rev 2.0 `<= 10 cm` ribbon guidance.

### FPGA RTL & Build Flow (Sipeed Tang Nano 20K — `GW2AR-LV18QN88C8/I7`)
- **PDM Receiver (`rtl/pdm_rx.v`):**
  - Set `SWAP_LR = 1` default to match the Knowles `SPH0641LU4H-1` Rev B datasheet (`SELECT = GND` even channels drive on falling clock edge / LOW phase; `SELECT = VDD` odd channels drive on rising edge / HIGH phase), retaining live runtime `swap_lr_en` override.
  - Extended `SAMPLE_TAP` to `0..14` with modulo-20 wraparound (default `11`, giving `93.8 ns` launch-to-sample / `~79 ns` net mic `t_DV` budget, tunable to `12..14`).
- **Front-End DSP (`rtl/pdm_chain_frontend.v`, `rtl/cic_compensator.v`, `rtl/biquad_state_ram.v`):**
  - Fully pipelined 4th-order CIC (`R = 8`, `4.8 MHz → 600 kHz`) to strictly **1 single 14-bit add/sub per 96 MHz clock cycle** across 4 integrator + 4 comb cycles (no multicycle SDC hacks required).
  - Added zero-DSP 3-tap CSD CIC droop compensator (`[-11, 86, -11] / 64`, `0.002 dB` ripple over `25–45 kHz`).
  - Narrowed the 160/160-cycle TDM 2-section DF-I Butterworth biquad multiplier to a true native **`18×18`** DSP block (`mul_a_reg` / `mul_b_reg` `signed [17:0]`, `mul_p_reg` `signed [35:0]`) with 32-cycle synchronous warm-reset RAM clear.
- **Snapshot Beamformer (`rtl/snapshot_beamformer.v`):**
  - Implemented zero-rolling-shutter Capture-Freeze-Compute `11×11` Delay-and-Sum beamformer (`4096×18` BSRAM + `121×112` `delay_rom`) with 16-bit Mitchell log2-float output (`> 108 dB` range, `0.0042 dB` float-decoded error).
  - Added `ST_SYNC_CAP` channel alignment state after `ST_LOG2` so frame boundaries never leave stale data at `sample_ram` index `0`.
- **UART Protocol v2 & Board Top (`rtl/uart_frame_tx.v`, `rtl/tang_nano_20k_top.v`, `rtl/synth_pdm_bist.v`):**
  - Converted `uart_frame_tx.v`'s `256×16` `frame_mem` ping-pong buffer to a reset-free synchronous simple dual-port BSRAM with 1-cycle registered read (`ST_WAIT`) so both Gowin EDA and Yosys/Apicula infer hard BSRAM cleanly.
  - Synchronized `btn_rst` into the synchronous reset path (`wire async_rst_n = pll_lock;`, zero combinational reset gating).
  - Added standalone 16-channel 35 kHz synthetic BIST wavefront generator (`rtl/synth_pdm_bist.v`).
- **Build Toolchains (`fpga/tang_nano_20k/`):**
  - Added Gowin EDA (`build_gowin.tcl`, `acoustic_camera.cst`, `acoustic_camera.sdc`) and open-source Yosys + `nextpnr-himbaechel` + Apicula (`Makefile`, `oss_constraints.py`, dual-purpose GPIO pack flags).

### Host GUI, Verification & CI
- **Acoustic Camera HUD (`host/acoustic_camera_gui.py`, `host/camera_cal.py`, `host/uart_stream_rx.py`):**
  - Replaced `cv2.resize` (`align_corners=False`) with cached corner-aligned separable Catmull-Rom bicubic weights (`~0.5 ms/frame`), locking the crosshair to **`0.00 px`** offset from the thermal heatmap peak across the full FOV (center, off-axis, edges, and corners).
  - Moved live UART reading and CRC-16 frame parsing into a dedicated background `SerialFrameReader` thread (with 64 KB Windows RX buffer sizing, disconnect HUD banner, and automatic/`R` reconnect).
  - Added aspect-ratio-preserving webcam center-cropping (`fit_camera_frame` for 16:9 cameras), cached `--sim` geometry, `matplotlib.colormaps` fallback, live FPGA hotkey hints (`B / L / R`), and unified `30.0 dB` default squelch.
- **Verification & CI (`sim/`, `tests/`, `.github/workflows/ci.yml`):**
  - Fixed `sim/tb_frontend.v` (parameterized `NB`, explicit `X`/`Z` mismatch rejection), `sim/tb_beamformer.v` (fixed early-exit loop + added Frame 2 off-axis pixel `85` check), `sim/tb_system_e2e.v` (Knowles datasheet DDR polarity + `SWAP_LR=1`), and `dsp/pdm_chain_sim.py` (`2 + 3 * N` CIC bit-width print).
  - Expanded automated test suite to **40 tests** covering physics, bit-exact RTL sims, multi-frame `ST_SYNC_CAP`, modulo-20 `SAMPLE_TAP`, BSRAM/DSP/coeff static checks, crosshair-to-heatmap tracking, threaded serial reader, and PCB/ERC/DRC/EMC validation.
  - Added `.github/workflows/ci.yml` (Python tests, `iverilog` sims, `verilator --lint-only -Wall`, and automated OSS CAD Suite Tang Nano 20K bitstream build with LUT/FF/BSRAM/Fmax job summary) and `.gitattributes` for clean LF line endings.
