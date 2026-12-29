# System & DSP Architecture

This document details the mathematical model, fixed-point FPGA pipeline, snapshot beamformer, UART wire protocol, and optical calibration pipeline implemented across [`dsp/`](../dsp), [`rtl/`](../rtl), and [`host/`](../host).

---

## 1. Acoustic Array Geometry: Vogel Golden-Angle Spiral

Legacy uniform circular arrays (UCA) suffer severe grating lobes and on-axis failure at 45 kHz on coarse grids. Rev 2.0 replaces the uniform ring with a deterministic **16-element Vogel Golden-Angle Spiral** (`dsp/beamformer_model.py:get_vogel_spiral_positions`):

- **Radial Aperture:** $R \in [22.0,\ 37.5]\text{ mm}$ (clears the central Ø 32 mm optical lens cutout and fits inside the Ø 90 mm PCB contour)
- **Starting Angle:** $\phi_0 = 310^\circ$, golden-angle increment $\approx 137.508^\circ$
- **Element Pairing:** Nearest-neighbor CCW pairing ensures `MK1..MK16` map cleanly to 8 DDR stereo PDM lanes (`DATA_0..7`), with 0-indexed even channels (`MK1, MK3, ..., MK15`) tied to `SELECT = GND` and 0-indexed odd channels (`MK2, MK4, ..., MK16`) tied to `SELECT = VDD`
- **Clock Quadrants:** Four isolated clock nets (`PDM_CLK_A..D`, 4 mics each) driven by `U1` (`SN74LVC125APWR`) with `33 Ω` inline series termination
- **Steering Grid:** Odd **11 × 11** (`121` pixels) over a `40°` FOV, placing exact boresight `(0°, 0°)` at pixel index **`60`** (row `5`, col `5`). At $f_s = 600\text{ kHz}$ decimated PCM, `max_delay = 57` samples (comfortably within the RTL `MAX_DELAY = 64` sample margin).

Verified continuous-time wavefront tests (`tests/test_beamformer.py`):
- On-axis and off-axis peaks localized within `<= 2.0°` across **25, 35, 40, and 45 kHz**
- Broadband (25–45 kHz, 9-tone) peak sidelobe level (PSL) `< -8.5 dB` (vs legacy 8×8 UCA failing on-axis at 45 kHz by `> 5°`)

See [`docs/images/array_beampattern.png`](images/array_beampattern.png) for the side-by-side comparison.

---

## 2. PDM-to-PCM DSP Frontend (`rtl/`)

### 2.1 DDR PDM Capture (`rtl/pdm_rx.v`)
- **System Clock:** `96.000 MHz` (`tang_nano_20k_pll.v` `rPLL`: `27 / 9 × 32 = 96.0 MHz`, `VCO = 768 MHz`)
- **PDM Clock Output:** `4.800 MHz` (`96 MHz / 20`, Pin 77)
- **Synchronization:** 2-FF input synchronizer on all 8 `pdm_data_in[7:0]` lines, `SAMPLE_TAP = 9`
- **Runtime Polarity Swap:** `swap_lr_en` flips L/R edge assignments live without resynthesizing (addresses datasheet `SELECT` edge-polarity verification on bring-up)

### 2.2 4th-Order Pipelined CIC Decimator (`rtl/pdm_chain_frontend.v`)
- **Decimation Ratio:** $R = 8$ (`4.8 MHz / 8 = 600.0 kHz` per channel)
- **Pipelining:** Splits the 4 integrator stages and 4 comb stages across separate `96 MHz` clock cycles so critical paths stay well under the `10.42 ns` period
- **Passband Droop:** Native `sinc^4` droop at 25–45 kHz is flattened by the downstream compensator

### 2.3 Zero-DSP CSD Droop Compensator (`rtl/cic_compensator.v`)
- **3-Tap Symmetric FIR:**
  $$H_{\text{comp}}(z) = \frac{-11 + 86\,z^{-1} - 11\,z^{-2}}{64}$$
- **Canonical Signed Digit (CSD):** Implemented purely with shifts and adds — **0 DSP multipliers**
- **DC Gain:** $(-11 + 86 - 11) / 64 = 64 / 64 = 1.000$ (exact unity)
- **Passband Flatness:** `0.002 dB` ripple across the ultrasonic band (enabled by default: `ENABLE_CIC_COMP = 1`; verified bit-exact against `dsp/cic_droop_comp.py` in `sim/tb_frontend.v`)

### 2.4 1-DSP TDM Bandpass Biquad (`rtl/pdm_chain_frontend.v` + `rtl/biquad_state_ram.v`)
- **Filter:** 2-section 25–45 kHz Butterworth bandpass in Direct Form I (DF-I), Q3.14 (18-bit signed) quantized coefficients stored in [`dsp/golden/biquad_coeffs.txt`](../dsp/golden/biquad_coeffs.txt)
- **State Storage:** `32 × 72`-bit distributed LUTRAM (`16` channels × `2` sections × four `18`-bit state words: `y2, y1, x2, x1`)
- **Warm-Reset Clear FSM:** On reset deassertion, `clr_en`/`clr_addr` sequentially clears all `32` entries in `32` clock cycles (`0.33 µs`), avoiding async reset flops on RAM arrays
- **TDM Initiation Interval:** Executes `ch = 0, sec = 0, step = 0` directly on `tdm_start`, pipelining M-reg, P-reg, and overlapped writeback through **1 DSP multiplier** for an exact **`160/160`-cycle** schedule (`16 ch × 10 cycles/ch = 160` cycles per `600 kHz` sample period @ `96 MHz` → hazard-free, `0` spare cycles; ch `15` writeback to addr `31` overlaps ch `0` read at addr `0` on cycle `160`)

---

## 3. Capture-Freeze-Compute Snapshot Beamformer (`rtl/snapshot_beamformer.v`)

To eliminate rolling-shutter smear when scanning `121` steering angles sequentially:

1. **`ST_WARMUP`:** Waits `128` decimated 16-channel samples for CIC and biquad settling.
2. **`ST_CAPTURE`:** Writes `CAPTURE_LEN = MAX_DELAY + 2^INTEGRATE_LOG2 = 64 + 128 = 192` simultaneous 16-channel samples into a single synchronous **`4096 × 18` BSRAM** (`sample_ram`, mapped to `4×` 18 Kb Gowin BSRAM blocks).
3. **`ST_LOAD_PX` / `ST_SWEEP` / `ST_DRAIN`:** Freezes `sample_ram` and sweeps all `121` pixels from [`rtl/delay_rom.hex`](../rtl/delay_rom.hex) over the **exact same 128-sample wavefront window**:
   - Sums 16 aligned `18`-bit signed samples into `acc_sum[21:0]`
   - Extracts exact `beam_sum_full[21:4]` (`18`-bit signed, avoids truncation skew)
   - Squares through a pipelined `18×18` multiplier (`1` DSP) into a `44`-bit accumulator (`POWER_ACC_BITS = 36 + 7 + 1`)
4. **`ST_LOG1` / `ST_LOG2` (Mitchell Log2-Float Encoder):** Compresses each `36`-bit mean power into a monotonic `16`-bit log2 code:
   - `0` → `0x0000`
   - `1` → `0x0400` (`1 << 10`)
   - Upper `6` bits = biased integer exponent $\lfloor \log_2(P) \rfloor + 1$, lower `10` bits = fractional linear mantissa
   - Matching decoder `dsp/beamformer_model.py:decode_log2_u16_db` achieves **`0.0042 dB` worst-case float-decoded error** (`< 0.27 dB` if read linearly as raw Mitchell log2) across `> 108 dB` dynamic range (a quiet `64 dB SPL` source at ~`100` PCM counts remains cleanly above zero).

---

## 4. UART Protocol v2 Wire Specification (`rtl/uart_frame_tx.v` ↔ `host/uart_stream_rx.py`)

Transmitted at **`921,600` baud, 8N1** (`CLKS_PER_BIT = 104` at `96.0 MHz`, `0.16%` baud error). Total frame size: **`252` bytes** (all multi-byte fields **little-endian**):

| Byte Offset | Size | Field | Value / Encoding |
| :---: | :---: | :--- | :--- |
| `0..3` | `4 B` | Sync Header | `0xAA 0x55 0xAA 0x55` |
| `4` | `1 B` | Format Byte | `0x2B` (Protocol v2, 11×11 Mitchell log2-u16) |
| `5` | `1 B` | Flags Byte | `{5'b0, bist_mode, swap_lr, cic_comp_en}` (`0x04` BIST, `0x02` swap, `0x01` CIC comp) |
| `6..7` | `2 B` | `frame_id` | `uint16 LE` rolling counter |
| `8..249` | `242 B` | Pixel Payload | `121 × uint16 LE` row-major 11×11 Mitchell log2 energies |
| `250..251` | `2 B` | CRC-16 | `uint16 LE`, **CRC-16/CCITT-FALSE** (`poly = 0x1021`, `init = 0xFFFF`, no reflect/xorout) over bytes `[4..249]` |

- **Known Test Vector:** `crc16_ccitt(b"123456789") == 0x29B1`
- **Resync Behavior (`AcousticFrameParser`):** Sliding-window `bytearray` keeps at most 3 trailing bytes on miss; on format mismatch or CRC failure it advances by **1 byte** (never discards an embedded valid header).

---

## 5. Optical Calibration & Acoustic Overlay (`host/`)

- **Pinhole Projection (`host/camera_cal.py`):** Maps acoustic steering angles $(\theta, \phi)$ over the `40°` FOV onto camera image coordinates via tangent pinhole projection ($\tan\theta / \tan(\text{FOV}_x/2)$) and provides inverse ROI lookup.
- **Sub-Pixel Localization (`host/acoustic_camera_gui.py`):** Bicubic upsampling of the `11×11` dB map plus 2D parabolic sub-pixel peak refinement.
- **Transparent Overlay:** Configurable dB squelch floor + smoothstep proportional alpha blending with `INFERNO`, `TURBO`, `PLASMA`, or `JET` colormaps, live dB colorbar, FOV brackets, and BGR slate-navy HUD.
- **Runtime Serial Commands:** Key `'b'` toggles FPGA BIST mode, `'l'` sends `'s'` to toggle L/R PDM polarity swap, `'r'` sends `'r'` to trigger soft reset.
