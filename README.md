# Ultrasonic Acoustic Camera (Tang Nano 20K + 4-Layer Vogel Spiral Array)

[![CI](https://github.com/novafang23/ultrasonic-acoustic-camera/actions/workflows/ci.yml/badge.svg)](https://github.com/novafang23/ultrasonic-acoustic-camera/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

An open-source, **~$65 BOM** 16-channel ultrasonic acoustic imager that visualizes compressed-air leaks, corona discharges, and bearing faults (25–45 kHz) overlaid in real time on optical video — built around a **Sipeed Tang Nano 20K (`GW2AR-LV18QN88C8/I7`)** FPGA and a custom **4-layer 0.8 mm JLCPCB (`JLC04081H-3313`)** Vogel Golden-Angle Spiral MEMS array PCB.

By comparison, commercial handheld acoustic imagers (e.g., Fluke ii900) typically retail near **$20,000**.

---

## Visual Overview

| Real-Time Acoustic HUD (`--sim`) | Array Beampattern (Vogel vs Ring) |
| :---: | :---: |
| ![GUI Overlay Demo](docs/images/gui_overlay_demo.png) | ![Array Beampattern](docs/images/array_beampattern.png) |

| Rev 2.0 4-Layer PCB (Top) | Rev 2.0 4-Layer PCB (Bottom) |
| :---: | :---: |
| ![PCB Top Render](docs/images/pcb_top.png) | ![PCB Bottom Render](docs/images/pcb_bottom.png) |

![DSP Chain Analysis](docs/images/dsp_chain_analysis.png)

---

## System Architecture

```mermaid
flowchart LR
    A["16x SPH0641LU4H-1\nVogel Golden-Angle Spiral\nR in [22.0, 37.5] mm"] -->|"8x DDR PDM\n(DATA_0..7)"| B["3x SRV05-4 ESD +\nSN74LVC125A Clock Buffer\n4x 33 ohm Quadrant Trees"]
    B -->|"J1 2x10 Header\n4.8 MHz CLK + 8 DATA"| C["Tang Nano 20K\nGW2AR-LV18QN88C8/I7\nrPLL: 27 -> 96.0 MHz"]
    C --> D["PDM RX\n(Live L/R Swap)\n+ BIST Generator"]
    D --> E["CIC-4 (R=8, 600 kHz)\n+ Zero-DSP CSD Comp\n+ 1-DSP TDM Biquad"]
    E --> F["Capture-Freeze\nSnapshot Beamformer\n4096x18 BSRAM, 11x11"]
    F --> G["Mitchell Log2-u16\nUART v2 Frame TX\nCRC-16 @ 921,600 baud"]
    G -->|"USB-C BL616"| H["OpenCV Acoustic HUD\nSub-Pixel Peak + dB Alpha\nHotkeys: B / L / R"]
```

---

## Tang Nano 20K Target Summary

| Metric | Specification |
| :--- | :--- |
| **Device** | Gowin `GW2AR-LV18QN88C8/I7` (Sipeed Tang Nano 20K) |
| **System Clock** | `rPLL`: `27.000 MHz / 9 × 32 = 96.000 MHz` (`PFD = 3.0 MHz`, `VCO = 768.0 MHz`) |
| **PDM Clock / Sample Rate** | `4.8 MHz` (`96 MHz / 20`, DDR stereo) → `600 kHz` decimated PCM (`R = 8`) |
| **DSP Frontend** | 4th-order pipelined CIC + zero-DSP 3-tap CSD compensator (`[-11, 86, -11]/64`, `0.002 dB` ripple) + 2-section 25–45 kHz Butterworth DF-I biquad (`Q3.14`) |
| **TDM Schedule** | 1-DSP time-multiplexed across 16 ch × 2 sections, exact `160`-cycle initiation interval (`160/160` cycles @ `96 MHz` / `600 kHz`, `0` spare cycles) + `32`-cycle warm-reset RAM clear |
| **Beamformer & Buffers** | Zero-rolling-shutter Capture-Freeze-Compute (`ST_SYNC_CAP` channel-aligned), `4096×18` `sample_ram` (`4× 18 Kb` BSRAM) + `121×112` `delay_rom` (`13.55 Kb`, up to `4× 18 Kb` BSRAMs or distributed ROM) + `256×16` `uart_frame_tx` ping-pong buffer (`1× 18 Kb` BSRAM), `11×11` odd grid (`40°` FOV, exact `(0°, 0°)` center at index `60`, `max_delay = 57` samples) |
| **Dynamic Range** | 16-bit Mitchell log2-float encoder (`0.0042 dB` worst-case float-decoded error; `< 0.27 dB` raw linear Mitchell log2, over `> 108 dB` range) |
| **Telemetry Link** | Protocol v2 (`252` bytes/frame, `uint16 LE` CRC-16/CCITT-FALSE) over onboard BL616 USB-UART @ `921,600` baud 8N1 |
| **Compute Throughput** | ~326 raw frames/s from beamformer pipeline (`0.32 ms` capture + `2.75 ms` 121-pixel sweep = `3.07 ms`/frame); `921,600` baud UART supports up to `~366 FPS` (`2.73 ms`/frame), so sustained streaming is beamformer-paced (`~326 FPS`) |
| **DSP Block Usage** | 2× native `18×18` multipliers (1× true `18×18` TDM biquad + 1× `18×18` beamformer squarer) |
| **Verified Utilization (`GW2AR-18C`)** | **Gowin EDA `V1.9.11.03`:** `6,498/20,736` Logic (`32%`: `2,113` LUT, `3,989` ALU, `66` SSRAM), `5,819/15,750` FF (`37%`, `0` latches), `11/46` BSRAM (`24%`), `2× MULT18X18` (`5%`), **`126.51 MHz`** Fmax (`+2.51 ns` setup / `+0.07 ns` hold, `291.3 mW`) · **OSS (`Yosys + nextpnr-himbaechel`):** `7,362` LUT4 (`35%`), `4,572` ALU (`29%`), `6,791` DFF (`43%`), `8/46` BSRAM (`17%`), `2× MULT18X18` (`4%`), **`104.87 MHz`** Fmax |
| **Standalone BIST** | On-chip 16-channel 35 kHz synthetic Vogel spiral PDM wavefront (`rtl/synth_pdm_bist.v`) for zero-hardware demos |

---

## Bill of Materials (~$65 Total System Estimate)

Exact array PCB BOM exported to [`pcb/fab/BOM_JLCPCB.csv`](pcb/fab/BOM_JLCPCB.csv) — **43/43 (100%) populated MPN & LCSC part numbers** across **7 unique line items** (`42` SMT in `CPL_JLCPCB.csv` + `1` THT `J1`):

| Designator | Qty | Value / MPN | Footprint | LCSC Part # | Est. Cost |
| :--- | :---: | :--- | :--- | :--- | :---: |
| `MK1..MK16` | 16 | `SPH0641LU4H-1` (Ultrasonic PDM MEMS Mic) | `Knowles_LGA-5_3.5x2.65mm` | `C2879853` | ~$24.00 |
| `C1..C16, C18` | 17 | `100nF` (`CL05B104KO5NNNC`) | `C_0402_1005Metric` | `C1525` | ~$0.25 |
| `C17` | 1 | `10uF` (`CL21A106KAYNNNE`) | `C_0805_2012Metric` | `C15850` | ~$0.08 |
| `R1..R4` | 4 | `33 Ω` (`0402WGF330JTCE`) | `R_0402_1005Metric` | `C25105` | ~$0.04 |
| `U1` | 1 | `SN74LVC125APWR` (Quad Clock Buffer) | `TSSOP-14_4.4x5mm_P0.65mm` | `C7828` | ~$0.25 |
| `D1..D3` | 3 | `SRV05-4` (4-ch ESD TVS Array) | `SOT-23-6` | `C127538` | ~$0.25 |
| `J1` | 1 | `BH254V-20P` (2×10 2.54 mm Box Header, THT) | `IDC-Header_2x10_P2.54mm_Vertical` | `C492444` | ~$0.20 |
| Array PCB | 1 | 4-Layer `JLC04081H-3313`, 0.8 mm FR4, ENIG, 90×99 mm | JLCPCB Promo Tier (`<=100×100 mm`) | — | ~$7.00 (5 pcs) |
| FPGA Board | 1 | Sipeed Tang Nano 20K (`GW2AR-LV18QN88C8/I7`) | Dev Board (USB-C BL616 + 27 MHz) | — | ~$28.00 |
| Camera + Harness | 1 | USB UVC Camera (Ø 32 mm lens mount) + 20-pin IDC ribbon | Off-the-shelf | — | ~$5.00 |
| **Total** | | **Complete Handheld Prototype** | | | **~$65** |

*Unit prices are approximate planning estimates and fluctuate with JLCPCB/LCSC stock and shipping.*

---

## Quickstart

```bash
# 1. Install Python dependencies and run the simulated Acoustic Camera GUI immediately
pip install -r requirements.txt
python host/acoustic_camera_gui.py --sim

# 2. Run the full automated verification suite (DSP + RTL Icarus Verilog + GUI + KiCad ERC/DRC + EMC)
python -m unittest discover -s tests -v
python sim/verify_all.py

# 3. Build & flash Sipeed Tang Nano 20K bitstream (commercial Gowin EDA or open-source Yosys/Apicula)
(cd fpga/tang_nano_20k && gw_sh build_gowin.tcl) # Gowin EDA
make -C fpga/tang_nano_20k oss flash-oss          # Open-source Yosys + nextpnr-himbaechel + openFPGALoader
```

---

## Verification Summary

| Suite / Tool | Result | Notes |
| :--- | :--- | :--- |
| `python -m unittest discover -s tests -v` | **40 / 40 PASSED** *(39 + 1 skipped without KiCad 10)* | Covers Vogel spiral continuous wavefront physics, CIC droop comp, Mitchell log2-u16 accuracy, UART v2 CRC-16 resync, Tang Nano 20K PLL/reset/CST/SDC/OSS/BSRAM/coeff checks, modulo-20 `pdm_rx` tap & multi-frame `ST_SYNC_CAP` sims, crosshair-to-heatmap alignment & threaded serial reader, PCB geometry/fab/hygiene, and full RTL + KiCad ERC/DRC/EMC (note: external KiCad/EMC analyzer scripts run only when installed alongside KiCad 10) |
| `python sim/verify_all.py` (Icarus Verilog) | **ALL PASSED** | `tb_frontend.v` (`ENABLE_CIC_COMP=0` & `1`, bit-exact, 1-adder/cycle CIC) + `tb_beamformer.v` (11×11 on-axis pixel 60 & off-axis pixel 85) + `tb_system_e2e.v` (datasheet-correct DDR PDM `SWAP_LR=1` → CRC-16 UART → Python GUI parser) |
| Gowin EDA `V1.9.11.03` (`gw_sh build_gowin.tcl`) | **PASS (`126.51 MHz` @ 96 MHz)** | `0` setup violations (`WNS = +2.512 ns`, Slow 0.95 V 85 °C), `0` hold violations (`WHS = +0.074 ns`, Fast 1.05 V 0 °C), `0` latches, `32%` Logic / `37%` FF / `24%` BSRAM / `2× MULT18X18`, `291.3 mW` (`33.7 °C` Tj), `.fs` bitstream built |
| OSS FPGA CI (`Yosys + nextpnr-himbaechel + Apicula`) | **PASS (`104.87 MHz` @ 96 MHz)** | Automated on every push in GitHub Actions: Verilator `-Wall` (`0` warnings on both tops), full PnR on `GW2AR-LV18QN88C8/I7`, packed `.fs` artifact uploaded |
| KiCad 10 ERC (`--severity-all`) | **0 errors** | 37 style-only `lib_symbol_mismatch` warnings against default KiCad 10 symbol styling; 0 electrical errors |
| KiCad 10 DRC (`--schematic-parity`) | **0 copper / clearance / silk / hole / thermal / unconnected / parity errors** | 16 intentional `lib_footprint_mismatch` warnings on `MK1..MK16` due to Knowles-specified `Ø0.65 mm` acoustic port drill (default library uses `0.50 mm`) |
| Gerber Completeness (`analyze_gerbers.py`) | **11 / 11 layers + PTH/NPTH complete (`0` errors)** | 1 benign `GR-004` heuristic note (140 SMD paste flashes = 100% of SMD pads vs 417 total copper flashes including vias, PTH, TP, and fiducials) |
| EMC Pre-Compliance (`analyze_emc.py`, FCC Class B) | **97.0 / 100 (`0` errors)** | 2 warnings (`CK-002`: `PDM_CLK_B` 108 mm; `GP-001`: `DATA_5` 92.3% plane coverage); 2 info notes (`EE-001`, 1× `DATA_1` `RP-001`); **0 `ES-002` ESD errors, 0 `VP-001` via-in-pad, 0 clock `RP-001`** |

> **Honest Scope & Bring-Up Disclosure:** Component datasheet PDFs are not bundled inside this repository. Prior to ordering fabricated PCBs or powering live sensors, confirm the `SPH0641LU4H-1` pinout, land pattern, and `SELECT` L/R clock-edge polarity against the official Knowles Rev B datasheet (`C2879853.pdf`). On hardware bring-up, `SELECT` polarity is live-swappable at runtime with keyboard `'l'` (sends UART `'s'` to FPGA; `'s'` in the GUI saves a PNG) or a `>1 s` hold on button `S2`.

---

## Documentation

- [`docs/architecture.md`](docs/architecture.md) — Vogel spiral math, fixed-point DSP chain, 160-cycle TDM schedule, snapshot beamformer, Mitchell log2-float format, UART Protocol v2 wire spec, and optical calibration
- [`docs/tang_nano_20k_bringup.md`](docs/tang_nano_20k_bringup.md) — Exact `J1` ↔ Tang Nano 20K pinout, Gowin/OSS build & flash commands, LED/button/UART controls, standalone BIST walkthrough, and bring-up checklist
- [`docs/pcb_design_review.md`](docs/pcb_design_review.md) — Formal 4-layer `JLC04081H-3313` design review, impedance & Helmholtz port math, Rev 1.0 vs Rev 2.0 comparison, JLCPCB ordering guide, and datasheet disclosures
- [`CHANGELOG.md`](CHANGELOG.md) — Full `v2.0.0` release notes across PCB, FPGA RTL, Host GUI, tests, and CI

## License

MIT License — see [`LICENSE`](LICENSE).
