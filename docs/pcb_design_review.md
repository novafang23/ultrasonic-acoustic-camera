# Rev 2.0 4-Layer PCB Design Review

**Board:** `90mm-ultrasonic-microphone-array` (Rev 2.0)  
**Target Fab / Stackup:** JLCPCB 4-Layer **`JLC04081H-3313`**, `0.8 mm` FR4, **ENIG** finish  
**Outline:** `90.0 × 99.0 mm` (Ø 90 mm main disk + 38 mm chamfered bottom connector tab, Ø 32.0 mm central optical lens cutout) — qualifies for the `<= 100 × 100 mm` promo tier.

Generated deterministically by [`pcb/rebuild_pcb.py`](../pcb/rebuild_pcb.py) using KiCad 10 `pcbnew` and a 2-layer (`F.Cu` + `In2.Cu`) bitmask A* Steiner router.

---

## 1. 4-Layer Stackup (`JLC04081H-3313`, 0.8 mm)

| Layer | Type / Material | Thickness | Purpose | Fill Ratio |
| :--- | :--- | :---: | :--- | :---: |
| `F.Cu` | Copper (1 oz) | `0.035 mm` | Components, local escapes, zero-via `PDM_CLK_IN`, solid GND pour | `76.4%` |
| `dielectric 1` | 3313 Prepreg ($\varepsilon_r = 4.1$) | `0.100 mm` | Controlled-impedance reference dielectric | — |
| `In1.Cu` | Copper (0.5 oz) | `0.0152 mm` | **Solid unbroken GND reference plane (zero traces)** | `83.5%` |
| `dielectric 2` | FR4 Core ($\varepsilon_r = 4.4$) | `0.500 mm` | Mechanical rigidity & core isolation | — |
| `In2.Cu` | Copper (0.5 oz) | `0.0152 mm` | `0.18 mm` (~`43 Ω` offset stripline) `DATA_0..7` & `PDM_CLK_A..D` buses + `VDD` tree | `77.7%` |
| `dielectric 3` | 3313 Prepreg ($\varepsilon_r = 4.1$) | `0.100 mm` | Controlled-impedance reference dielectric | — |
| `B.Cu` | Copper (1 oz) | `0.035 mm` | **Solid unbroken GND acoustic baffle & EMI shield (zero traces)** | `83.5%` |

- **Trace Impedance:** On `F.Cu` (`0.035 mm` Cu over `0.10 mm` 3313 prepreg, $\varepsilon_r = 4.1$), `0.18 mm` traces form an ~`45 Ω` microstrip. On `In2.Cu` (`0.0152 mm` Cu sandwiched `0.10 mm` above `B.Cu` GND and `0.50 mm` below `In1.Cu` GND), `0.18 mm` traces form an **~`43 Ω` offset stripline** — well-matched to the `4.8 MHz` PDM clock harmonic edges with `33 Ω` series source termination.
- **Physical Camera Mounting Orientation:** Mount the PCB with the smooth **`B.Cu` acoustic baffle facing forward toward the target scene** and components/`J1` on `F.Cu` facing back toward the operator/FPGA, with the UVC camera lens behind `F.Cu` looking forward through the Ø 32 mm cutout and image-up pointing away from the bottom `J1` connector tab.
- **Acoustic Port Physics:** `0.65 mm` NPTH ports through the `0.8 mm` board form short, wide Helmholtz cavities whose resonant frequency sits well above the `25–45 kHz` ultrasonic operating band, minimizing acoustic roll-off and phase distortion across the 16 channels.
- **Vogel Spiral Accuracy:** All 16 `MK1..MK16` acoustic port centers match `dsp/beamformer_model.py:get_vogel_spiral_positions(16)` within **`<= 0.01 mm`**, verified automatically by `tests/test_pcb_drc.py`.

---

## 2. Electrical & Mechanical Highlights

- **Quadrant Clock Tree:** `U1` (`SN74LVC125APWR`, `C7828`) fans `PDM_CLK_IN` out to 4 isolated quadrant branches (`1Y→B`, `2Y→C`, `3Y→D`, `4Y→A`) through inline `33 Ω` `0402` resistors (`R1..R4`, `C25105`). `PDM_CLK_IN` routes **100% on `F.Cu` with zero vias** (`0` `RP-001` return-path errors).
- **ESD Protection:** `3× SRV05-4` (`C127538`, `D1..D3`) protect all 8 `DATA_0..7` lines plus `PDM_CLK_IN` right above `J1` (`D3` unused pins `3, 4, 6` tied to `GND`).
- **Decoupling & Return Paths:** Every mic `MK1..16` has a paired `100 nF` `0402` cap (`C1..C16`, `C1525`) placed inline with pad 5 (`2.91 mm` center-to-center `<= 3.0 mm` rule, zero courtyard or silkscreen overlap). `C17` (`10 µF` `0805`, `C15850`) + `C18` (`100 nF` `0402`) sit directly at `U1`. Board contains **234 vias** (`0.58 mm` pad / `0.30 mm` drill, `0.14 mm` annular ring), including **80 signal/power vias** with **79** paired to a companion `GND` stitching via within `<= 0.98 mm` (`min_vv = 0.88 mm`), **2–3 dedicated GND vias within `< 3.0 mm`** of each ESD array (`D1..D3`, `0` `ES-002` findings), and **0 via-in-pad (`VP-001`)** violations.
- **Optical & Assembly Clearances:** `J1` (`BH254V-20P`, `C492444`) sits on the bottom tab **`>= 20 mm` clear** of the Ø 32 mm lens hole edge; `3×` fiducials (`FID1..3`), `4×` M2.5 mounting holes (`H1..4`), and `4×` test points (`TP1` `PDM_CLK_IN`, `TP2` `VDD`, `TP3` `GND`, `TP4` `DATA_0`).
- **Zone Connections:** `F.Cu` uses `ZONE_CONNECTION_THT_THERMAL` (solid low-inductance SMD GND connections, thermal relief on `J1` PTH pins); `In1.Cu`, `In2.Cu`, and `B.Cu` use `ZONE_CONNECTION_FULL`.

---

## 3. Rev 1.0 (Original 2-Layer) vs Rev 2.0 (Upgraded 4-Layer)

| Audit Metric | Rev 1.0 (Original) | Rev 2.0 (Current) |
| :--- | :---: | :---: |
| Layer Count / Stackup | 2-layer, generic | **4-layer `JLC04081H-3313` (0.8 mm, ENIG)** |
| Acoustic Array Geometry | Uniform circular ring | **Vogel Golden-Angle Spiral (`R ∈ [22.0, 37.5] mm`)** |
| Clock Buffering / ESD | None | **`SN74LVC125APWR` + 4× `33 Ω` + 3× `SRV05-4`** |
| BOM MPN / LCSC Coverage | Incomplete | **43 / 43 (100%, 7 unique LCSC parts)** |
| KiCad ERC Errors | Multiple | **0 errors** (37 style-only `lib_symbol_mismatch` warnings) |
| KiCad DRC Copper / Clearance / Hole / Silk Errors | 16 `hole_clearance` + layout issues | **0 errors** (16 intentional `lib_footprint_mismatch` warnings for Ø 0.65 mm Knowles port drill) |
| Unconnected Items | > 0 | **0** |
| Schematic Parity Issues | Unverified / mismatches | **0** |
| Cross-Analysis Findings | — | **0** |
| Gerber Set | Incomplete / 2-layer | **11 / 11 layers + PTH/NPTH drills (`complete = True`)** |
| **FCC Class B EMC Risk Score** (`analyze_emc.py`) | **59.5 / 100** | **97.0 / 100 (`0` errors, `2` warnings)** |

### Remaining Benign Warnings & Info Notes
- **16× `lib_footprint_mismatch` (KiCad DRC warning):** Intentional customization of `Knowles_LGA-5_3.5x2.65mm` NPTH acoustic port drill from KiCad's default `0.50 mm` to **`0.65 mm`** to clear solder-paste/FR4 tolerance for bottom-port MEMS microphones.
- **37× `lib_symbol_mismatch` (KiCad ERC warning):** Cosmetic formatting differences between embedded symbols in the generated schematic and KiCad 10's installed standard libraries; zero electrical errors.
- **`PM-002` on `H5` (PCB analyzer mechanical artifact):** `H5` (`Lens_Aperture_32mm_NPTH`, `exclude_from_bom`) is a pure Fab/Courtyard marker (`R = 16.25 mm`) drawn around the internal Ø 32 mm Edge.Cuts camera cutout (`R = 16.0 mm`); it has zero pads and zero copper.
- **`GR-004` (Gerber heuristic warning):** Reports `140` `F.Paste` flashes vs `417` `F.Cu` flashes (`34%`). All **140/140 SMD pads** have solder paste; the remaining 277 copper features are 234 vias, 20 `J1` PTH pins, 4 test points, 3 fiducials, and 16 acoustic rings that correctly have **no** solder paste.
- **`CK-002` (EMC warning):** `PDM_CLK_B` total Steiner length is `108 mm` (just above the `100 mm` heuristic threshold); source-terminated with `33 Ω` at `R1` over an unbroken `In1.Cu` ground plane with zero `RP-001` clock errors.
- **`GP-001` (EMC warning):** `DATA_5` shows `92.3%` reference-plane coverage over `44.6 mm` due to standard via/pad anti-pad clearances near the `D2`/`J1` cluster (no plane splits; `0` `PS-002` cross-analysis findings).
- **`RP-001` (EMC info on `DATA_1`):** Single low-edge-rate data via transition sits marginally outside `1.0 mm` of a GND stitching via (`79/80` signal vias stitched `<= 0.98 mm`; `info` severity only; all clock nets have `0` `RP-001` findings).
- **`EE-001` (EMC info):** Standard board-cavity resonance note (`748 MHz` fundamental for `90×99 mm` FR4).
- **Rev 2.0 `J1` Ribbon Crosstalk Note:** `J1` places `DATA_0..7` and `PDM_CLK_IN` on consecutive ribbon pins `1..9` with GND on pin `10` and pins `13..20`. Keep the Rev 2.0 IDC ribbon `<= 10 cm` (or use twisted signal-GND pairs); Rev 2.1 should interleave GND on every alternate row.

---

## 4. JLCPCB Fabrication & SMT Assembly Guide

All ready-to-upload files are located in [`pcb/fab/`](../pcb/fab):

1. **Bare PCB Upload:** [`pcb/fab/90mm-ultrasonic-microphone-array-gerbers.zip`](../pcb/fab/90mm-ultrasonic-microphone-array-gerbers.zip)
   - Layers: **4** · Dimensions: `90 × 99 mm` · Thickness: **`0.8 mm`**
   - Controlled Impedance Stackup: **`JLC04081H-3313`**
   - Surface Finish: **ENIG** (recommended for flat `LGA-5` MEMS reflow)
   - Note: confirm JLCPCB accepts the `0.65 mm` NPTH acoustic port holes inside `MK1..16` (standard minimum NPTH is `0.5 mm`).
2. **SMT Assembly (Top Side Only):**
   - BOM: [`pcb/fab/BOM_JLCPCB.csv`](../pcb/fab/BOM_JLCPCB.csv)
   - CPL / Pick-and-Place: [`pcb/fab/CPL_JLCPCB.csv`](../pcb/fab/CPL_JLCPCB.csv)
   - `J1` (`BH254V-20P`) is THT and intentionally excluded from `CPL_JLCPCB.csv` for manual soldering (note this in JLCPCB assembly order comments so their DFM tool does not flag the missing CPL row, or select JLCPCB THT hand-soldering).
   - **Important:** Visually verify pin-1 orientation on `MK1..MK16`, `U1`, and `D1..D3` in JLCPCB's DFM preview before confirming production.

---

## 5. Datasheet & Verification Scope Disclosure

- No local vendor datasheet PDFs are stored inside this repository.
- Before submitting a fabrication order, cross-check `SPH0641LU4H-1` (`C2879853`), `SN74LVC125APWR` (`C7828`), `SRV05-4` (`C127538`), and `BH254V-20P` (`C492444`) footprints, pin-1 markings, reflow profiles, and `SPH0641LU4H-1` `SELECT` polarity against official manufacturer PDFs.
- Preview renders: [`docs/images/pcb_top.png`](images/pcb_top.png) and [`docs/images/pcb_bottom.png`](images/pcb_bottom.png).
