# Ultrasonic Acoustic-Camera Front-End Upgrade & Beamforming Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Upgrade the 16-channel ultrasonic PDM front-end with BRAM-based state storage, CIC droop compensation, unified automated test suites, and a real-time Delay-and-Sum (DAS) acoustic camera beamforming core with host streaming.

**Architecture:** 
1. **RTL Front-End Optimization:** Replace the 2,304 flip-flop shift registers (`ring0`, `ring1`) with dual-port block RAM / distributed RAM addressing, reducing flip-flop utilization by over 55% for broad FPGA compatibility.
2. **Spectral Flatness Enhancement:** Insert an efficient 3-tap FIR CIC droop compensator between the CIC decimation stage and the biquad bandpass filter to flatten the 25 kHz–45 kHz passband.
3. **Acoustic Camera Beamformer:** Implement a 16-channel Delay-and-Sum (DAS) beamformer computing energy steering vectors across an $M \times N$ angular grid (azimuth $\theta$, elevation $\phi$) to output 2D acoustic intensity frames.
4. **Host Interface & Visualization:** Provide an AXI4-Stream packetizer and Python/OpenCV acoustic heat-map overlay pipeline.

**Tech Stack:** Verilog-2012, Icarus Verilog (`iverilog`), `vvp`, Python 3.12+, NumPy, SciPy, Matplotlib, OpenCV.

**Spec:** Ultrasonic Acoustic-Camera Front-End Architecture (16 PDM microphones @ 4.8 MHz, CIC $R=8$, Butterworth Bandpass 25–45 kHz, $F_s = 600\text{ kHz}$).

## Global Constraints

- **System Clock:** 96.0 MHz strictly synchronous domain (`clk_96m`).
- **Bit-Exact Numerical Precision:** All fixed-point operations must maintain bit-exact correspondence between Python simulation models and Verilog RTL.
- **Timing Constraint:** All 16 channels must complete processing within 160 clock cycles per sample period ($600\text{ kHz}$).
- **Language Standard:** Synthesizable Verilog-2012 compatible with Icarus Verilog, Vivado, Gowin EDA, and Yosys.

## Review Focus

1. **Circular Ring vs BRAM Alignment:** Ensure BRAM address generator does not introduce read-latency offset between channel indices $0..15$.
2. **CIC Droop Compensation Peak Dynamic Range:** Ensure the compensation filter coefficients do not induce intermediate word-length overflow in 14-bit arithmetic.
3. **Beamformer Integer Delay Quantization:** Check spatial phase quantization error at $600\text{ kHz}$ sample rate and determine whether fractional delay interpolation is required for the microphone geometry.
4. **Saturation & Clipping Under Full-Scale In-Phase Acoustic Signals:** Verify that 16 coherent in-phase channels summing together do not wrap around in the beamformer accumulator.
5. **Cross-Platform Test Execution:** Verify tests execute seamlessly on Windows PowerShell and POSIX shells without relative path failures.

---

### Task 1: Fix Repository Import Paths & Standardize Verification Suite

**Files:**
- Modify: `files_2/gen_vectors.py:1-4`
- Modify: `files_2/run.sh:1-7`
- Create: `files_2/verify_all.py`
- Test: `files_2/verify_all.py`

**Interfaces:**
- Consumes: `files/pdm_chain_sim.py`, `files_2/pdm_chain_frontend.v`, `files_2/tb.v`
- Produces: `verify_all.py` standalone test runner returning exit code 0 on complete bit-exact match.

- [ ] **Step 1: Write the failing test in `files_2/verify_all.py`**

```python
import os, subprocess, sys

def test_full_pipeline():
    # Must resolve imports regardless of working directory
    res = subprocess.run([sys.executable, "gen_vectors.py"], capture_output=True, text=True, cwd="files_2")
    assert res.returncode == 0, f"gen_vectors failed: {res.stderr}"
    sim = subprocess.run(["iverilog", "-g2012", "-o", "sim.vvp", "tb.v", "pdm_chain_frontend.v"], capture_output=True, text=True, cwd="files_2")
    assert sim.returncode == 0, f"iverilog failed: {sim.stderr}"
    vvp = subprocess.run(["vvp", "sim.vvp"], capture_output=True, text=True, cwd="files_2")
    assert "RESULT: PASS (bit-exact)" in vvp.stdout, f"vvp failed: {vvp.stdout}"

if __name__ == "__main__":
    test_full_pipeline()
    print("ALL TESTS PASSED")
```

- [ ] **Step 2: Run test to verify it fails**

Run: `python files_2/verify_all.py`
Expected: FAIL with `ModuleNotFoundError: No module named 'pdm_chain_sim'`

- [ ] **Step 3: Fix `files_2/gen_vectors.py` and `files_2/run.sh`**

In `files_2/gen_vectors.py`, replace line 2:
```python
import os, sys, numpy as np
base_dir = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(base_dir, "..", "files"))
sys.path.insert(0, os.path.join(base_dir, ".."))
import pdm_chain_sim as S
```

- [ ] **Step 4: Run test to verify it passes**

Run: `python files_2/verify_all.py`
Expected: PASS with `CIC ch0: 3000 samples checked, 0 mismatches`, `PCM all : 48000 samples checked, 0 mismatches`, `RESULT: PASS (bit-exact)`.

- [ ] **Step 5: Commit changes**

```bash
git add files_2/gen_vectors.py files_2/verify_all.py files_2/run.sh
git commit -m "fix: resolve import path and add automated verification runner"
```

---

### Task 2: Implement 3-Tap CIC Droop Compensation FIR Filter

**Files:**
- Create: `files/cic_droop_comp.py`
- Create: `files_2/cic_compensator.v`
- Modify: `files/pdm_chain_sim.py`
- Test: `tests/test_cic_comp.py`

**Interfaces:**
- Consumes: 14-bit signed CIC output at 600 kHz (`signed [13:0] cic_in`)
- Produces: 14-bit signed flattened signal (`signed [13:0] comp_out`) with $<0.5\text{ dB}$ passband ripple across 25–45 kHz.

- [ ] **Step 1: Write failing mathematical unit test for CIC droop compensator**

```python
import numpy as np
from cic_droop_comp import design_cic_compensator, apply_compensator

def test_cic_passband_flatness():
    # Passband 25k to 45k at fs=600k, CIC N=4, R=8
    coeffs = design_cic_compensator(N=4, R=8, fs=600_000, f_pass=(25_000, 45_000))
    ripple_db = apply_compensator(coeffs, N=4, R=8, fs=600_000, f_pass=(25_000, 45_000))
    assert ripple_db < 0.5, f"CIC passband droop exceeds 0.5 dB: {ripple_db} dB"
```

- [ ] **Step 2: Run test to verify it fails**

Run: `python -m unittest tests/test_cic_comp.py`
Expected: FAIL with `ModuleNotFoundError: No module named 'cic_droop_comp'`

- [ ] **Step 3: Implement `design_cic_compensator` and `apply_compensator`**

Implement symmetric 3-tap FIR compensator with transfer function:
$$H_{\text{comp}}(z) = -c \cdot z + (1 + 2c) - c \cdot z^{-1}$$
Quantize $c$ to integer shift/add arithmetic for zero-multiplier FPGA implementation.

- [ ] **Step 4: Implement Verilog module `files_2/cic_compensator.v`**

Implement single-cycle pipeline:
```verilog
module cic_compensator (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        valid_in,
    input  wire signed [13:0] din,
    output reg         valid_out,
    output reg  signed [13:0] dout
);
```

- [ ] **Step 5: Run tests to verify passband flatness and bit-exact RTL simulation**

Run: `python -m unittest tests/test_cic_comp.py`
Expected: PASS with ripple $<0.5\text{ dB}$.

- [ ] **Step 6: Commit**

```bash
git add files/cic_droop_comp.py files_2/cic_compensator.v tests/test_cic_comp.py
git commit -m "feat: add 3-tap zero-DSP CIC droop compensation filter"
```

---

### Task 3: Replace Flip-Flop Ring Registers with Dual-Port RAM State Storage

**Files:**
- Create: `files_2/biquad_state_ram.v`
- Modify: `files_2/pdm_chain_frontend.v`
- Test: `files_2/tb.v`

**Interfaces:**
- Consumes: `clk_96m`, `rst_n`, channel index `[3:0] ch_idx`, section index `sec_idx`
- Produces: 72-bit state word `{y2, y1, x2, x1}` with 1-cycle synchronous read latency.
- Reduces FPGA flip-flop utilization by 2,304 registers.

- [ ] **Step 1: Write testbench assertion in `files_2/tb.v` for RAM-based latency**

Add check ensuring state for channel $k$ is read ahead during step 0 and written back during step 2.

- [ ] **Step 2: Run simulation to confirm pipeline gap**

Run: `cd files_2; iverilog -g2012 -o sim.vvp tb.v pdm_chain_frontend.v; vvp sim.vvp`
Expected: Verify cycle budget accommodates 1-cycle BRAM read address phase.

- [ ] **Step 3: Implement `biquad_state_ram.v` and integrate into `pdm_chain_frontend.v`**

```verilog
module biquad_state_ram (
    input  wire        clk,
    input  wire        we,
    input  wire [4:0]  addr_r,  // {sec_idx, ch_idx}
    input  wire [4:0]  addr_w,
    input  wire [71:0] din,
    output reg  [71:0] dout
);
    reg [71:0] mem [0:31];
    always @(posedge clk) begin
        if (we) mem[addr_w] <= din;
        dout <= mem[addr_r];
    end
endmodule
```

- [ ] **Step 4: Run simulation to verify bit-exact pass**

Run: `cd files_2; python verify_all.py`
Expected: `RESULT: PASS (bit-exact)` across all 48,000 samples.

- [ ] **Step 5: Commit**

```bash
git add files_2/biquad_state_ram.v files_2/pdm_chain_frontend.v
git commit -m "refactor: replace flip-flop ring registers with synthesizable block RAM"
```

---

### Task 4: Design 16-Channel Delay-and-Sum (DAS) Beamformer RTL

**Files:**
- Create: `files/beamformer_model.py`
- Create: `files_2/das_beamformer.v`
- Create: `files_2/tb_beamformer.v`
- Test: `tests/test_beamformer.py`

**Interfaces:**
- Consumes: 16-channel PCM stream (`pcm_valid`, `pcm_ch_idx[3:0]`, `pcm_out[17:0]`)
- Produces: Steering power output `wire signed [31:0] beam_power` and pixel coordinate `[5:0] pixel_idx` for an $8 \times 8$ focal grid.

- [ ] **Step 1: Write Python reference model for Delay-and-Sum beamforming**

Define microphone array geometry $\vec{r}_m = (x_m, y_m, z_m)$, calculate flight time delays $\tau_m(\theta, \phi) = \frac{\vec{k}(\theta, \phi) \cdot \vec{r}_m}{c_{\text{sound}}}$, and compute steering sum:
$$s(t, \theta, \phi) = \sum_{m=0}^{15} x_m\left(t - \tau_m(\theta, \phi)\right)$$

- [ ] **Step 2: Write failing Verilog testbench `files_2/tb_beamformer.v`**

Drive 16 channels with a known steering angle delay profile and assert peak output matches target pixel.

- [ ] **Step 3: Implement `files_2/das_beamformer.v`**

Implement circular delay line buffer (16 channels $\times 64$ samples) using dual-port block RAM, delay tap table ROM for 64 focal points ($8 \times 8$ grid), and accumulator with squared magnitude energy detector ($P = \sum s^2$).

- [ ] **Step 4: Run testbench simulation**

Run: `cd files_2; iverilog -g2012 -o sim_bf.vvp tb_beamformer.v das_beamformer.v; vvp sim_bf.vvp`
Expected: `BEAMFORMER RESULT: PASS - Peak detected at target angle`.

- [ ] **Step 5: Commit**

```bash
git add files/beamformer_model.py files_2/das_beamformer.v files_2/tb_beamformer.v
git commit -m "feat: implement 16-channel ultrasonic delay-and-sum beamformer"
```

---

### Task 5: Build Real-Time Host Streaming & Heatmap Visualizer

**Files:**
- Create: `host/uart_stream_rx.py`
- Create: `host/acoustic_camera_gui.py`
- Test: `tests/test_gui_stream.py`

**Interfaces:**
- Consumes: Serial/UART byte stream from FPGA emitting 64-pixel energy frames at 30–60 FPS.
- Produces: Real-time OpenCV window blending optical webcam feed with jet-colormap ultrasonic acoustic heatmap.

- [ ] **Step 1: Write synthetic streaming mock test in `tests/test_gui_stream.py`**

Test frame synchronization parser with 4-byte header `0xAA 0x55 0xAA 0x55`, 64 16-bit energy pixels, and 16-bit CRC checksum.

- [ ] **Step 2: Implement packet decoder in `host/uart_stream_rx.py`**

- [ ] **Step 3: Implement OpenCV visualizer in `host/acoustic_camera_gui.py`**

Interpolate $8 \times 8$ acoustic energy matrix to $640 \times 480$ using bicubic interpolation, apply colormap (e.g. `cv2.COLORMAP_JET`), alpha-blend onto optical video stream at $50\%$ transparency, and render crosshairs at the peak intensity coordinate.

- [ ] **Step 4: Run test to verify parser and rendering**

Run: `python -m unittest tests/test_gui_stream.py`
Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add host/uart_stream_rx.py host/acoustic_camera_gui.py tests/test_gui_stream.py
git commit -m "feat: add real-time acoustic camera visualizer with optical video overlay"
```
