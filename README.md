# STM32F103 Real-Time Fixed-Point Voice DSP & HIL Verification (`v1.0.0`)

[![CI](https://github.com/eisenshurei/stm32-dsp-filter/actions/workflows/ci.yml/badge.svg)](https://github.com/eisenshurei/stm32-dsp-filter/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![MCU](https://img.shields.io/badge/MCU-STM32F103C8T6%20%40%2072MHz%20(No%20FPU)-00599C.svg)]()

Hardware-in-the-Loop (HIL) fixed-point audio DSP benchmark and architectural trade-off study on a low-cost **STM32F103C8T6** (ARM Cortex-M3 @ 72 MHz, **no hardware FPU**, 64 KB Flash / 20 KB RAM).

Instead of stopping at offline double-precision simulation, this repository answers four production engineering questions on real silicon under a strict **48 kHz real-time budget (1,500 CPU cycles/sample = 20.83 µs/sample)**:
1. **Real-time feasibility**: Software `float32` vs. hand-tuned `Q31`/`Q15` fixed-point (real `9.93×`–`15.75×` speedup measured on-chip via debug-independent hardware-chained 32-bit `TIM2 -> TIM3`).
2. **High-Q pole sensitivity**: Why narrowband bandstop IIR (`max|p| = 0.9882`) suffers a **`22.1 dB` notch-depth collapse** and **`25.1 dB` SQNR loss** in `Q15`, and why `Q31` Direct Form I + 64-bit MAC (`SMULL`/`SMLAL`) eliminates it.
3. **Architecture selection boundary**: Why a 529-tap linear-phase FIR—despite winning offline SNR (`23.09 dB`)—overloads Cortex-M3 at **`282.0% CPU`** at 48 kHz even after symmetric folding + 4× unrolling, forcing either 4-section `Q31` bandstop IIR (`21.2% CPU`) or front-end decimation to 16 kHz.
4. **Defensive boundary verification**: Bit-exact **`0 LSB`** hardware-vs-host parity across **20,101 frames (2,572,928 samples)**, live MCU fault-injection (invalid-mode rejection + 1-bit CRC corruption recovery), and ASan/UBSan native C11 boundary CI.

---

## Architecture & HIL Verification Loop

```text
[Host Python HIL Driver]                              [STM32F103C8T6 @ 72 MHz, No FPU]
1. Public Domain 48 kHz speech (LJ037-0171)           1. USART1 @ 921,600 bps
   + 3260 Hz single-tone interference (SNR 16.0 dB)      DMA1_Ch5 Circular RX Ring (1024 B)
2. Binary frame [55 AA|CMD|LEN|128x int16|CRC16] ---> 2. CRC-16/CCITT-FALSE parser & mode switch
                                                      3. Hardware 32-bit TIM2->TIM3 (72 MHz)
                                                         strictly brackets dsp_kernels_process()
3. Verify CRC-16, exact 0 LSB match vs C/Py sim  <--- 4. DMA1_Ch4 TX [AA 55|RSP|Cycles|Sat|PCM|CRC16]
4. Export hardware-processed WAV + CSV + 300 DPI figs 5. Auto-detected 0.96" OLED telemetry (PB8/PB9)
```

- **Firmware footprint** (`arm-none-eabi-gcc 15.2.1 -O2 -Wall -Wextra -Werror`, 0 warnings): **Flash `14,380 B` (21.94%) / RAM `9,024 B` (44.06%)**.
- **Public Domain audio asset**: Resampled from [LJ Speech Dataset v1.1](https://keithito.com/LJ-Speech-Dataset/) (`LJ037-0171.wav`, Public Domain) `22,050 Hz -> 48,000 Hz`, 7.58 s (363,904 samples = 2,843 full 128-sample frames), zero personal voice data.

---

## Real STM32F103C8T6 Hardware Benchmark Results (`v1.0.0`)

> Full run: **20,101 frames / 2,572,928 samples**, **`0` CRC errors**, **`0` dropped frames**, **`0` saturation overflows**, **`0 LSB`** max deviation across all fixed-point modes vs. offline reference. Live fault-injection probe (invalid mode `0xFE` + flipped CRC recovery): **PASS**.

| Mode | Algorithm & Numeric Format | Cycles / Sample (`TIM2->TIM3`) | µs / Sample | 48 kHz CPU (Mean / Max) | 48 kHz Real-Time | 3260 Hz Drop (dB) | Aligned SNR (dB) | SQNR vs f64 (dB) | HW vs Sim Max Diff | Audible Hardware WAV |
|---|---|---:|---:|---:|---|---:|---:|---:|---:|---|
| `0` | `BYPASS` Loopback | `22.9` | `0.32` | `1.53% / 1.53%` | PASS | `0.00` | `16.00` | — | `0 LSB` | [hw_mode0_bypass.wav](results/audio_samples/hw_mode0_bypass.wav) |
| `1` | 8-ord Bandstop SOS IIR (`float32` soft-FP) | `3,159.9` | `43.89` | `210.66% / 211.64%` | **OVERLOAD** | `108.49` | `11.48` | `79.36` | soft-FP ref | [hw_mode1_iir_bs_f32.wav](results/audio_samples/hw_mode1_iir_bs_f32.wav) |
| `2` | **8-ord Bandstop SOS IIR (`Q31` DF-I + 64b MAC)** | **`318.2`** | **`4.42`** | **`21.21% / 21.23%`** | **PASS (Flagship)** | **`109.54`** | **`11.48`** | **`79.36`** | **`0 LSB`** | [hw_mode2_iir_bs_q31.wav](results/audio_samples/hw_mode2_iir_bs_q31.wav) |
| `3` | 8-ord Bandstop SOS IIR (`Q15` control) | `186.9` | `2.60` | `12.46% / 12.46%` | PASS | `87.45` | `11.48` | `54.23` | `0 LSB` | [hw_mode3_iir_bs_q15.wav](results/audio_samples/hw_mode3_iir_bs_q15.wav) |
| `4` | **23-ord Lowpass SOS IIR (`Q31` 12-SOS)** | `891.8` | `12.39` | **`59.45% / 59.47%`** | **PASS** | `46.41` | `7.58` | `78.74` | **`0 LSB`** | [hw_mode4_iir_lp_q31.wav](results/audio_samples/hw_mode4_iir_lp_q31.wav) |
| `5` | 241-tap Lowpass FIR (`Q15` sym-folded) | `1,953.4` | `27.13` | `130.23% / 130.23%` | OVER @48k (`43.4%` @16k) | `55.86` | `8.80` | `75.21` | `0 LSB` | [hw_mode5_fir_lp_q15.wav](results/audio_samples/hw_mode5_fir_lp_q15.wav) |
| `6` | 241-tap Lowpass FIR (`float32`, 200 frames) | `30,757.8` | `427.19` | `2050.52% / 2064.59%` | **OVERLOAD** | `52.68` | `7.78` | `82.71` | soft-FP ref | — |
| `7` | 529-tap Bandstop FIR (`Q15` sym-folded) | `4,230.5` | `58.76` | `282.03% / 282.04%` | **OVERLOAD** | `59.07` | `23.09` | `73.03` | `0 LSB` | [hw_mode7_fir_bs_q15.wav](results/audio_samples/hw_mode7_fir_bs_q15.wav) |

- **Key Measured Speedups**:
  - **8-ord Bandstop IIR**: `Q31` vs `float32` = **`9.93×` faster** (`210.7% -> 21.2% CPU` @ 48 kHz, zero SNR degradation).
  - **241-tap Lowpass FIR**: `Q15` symmetric-folded + 4× unrolled vs `float32` = **`15.75×` faster** (`2050.5% -> 130.2% CPU`).
- **Clean Reference Audio**: [clean_ljspeech_48k.wav](results/audio_samples/clean_ljspeech_48k.wav) | **Structured Data**: [stm32_dsp_benchmark.csv](results/stm32_dsp_benchmark.csv) | **Full Report (ZH)**: [docs/benchmark_report.md](docs/benchmark_report.md)

### Hardware Charts (300 DPI)

![STM32F103 CPU Speedup & Precision Trade-off](results/figures/fig1_stm32_cpu_speedup.png)

![STM32F103 Real Output Spectra & Q31 vs Q15 Notch Zoom](results/figures/fig2_stm32_hw_spectra.png)

---

## Hardware Debugging Highlight: `DWT->CYCCNT` -> Hardware-Chained `TIM2->TIM3`

Initial firmware (`v1.0`) relied on Cortex-M3 `DWT->CYCCNT`, which silently read `0` on standalone boards without an active SWD trace session. In `v1.1`, profiling was rebuilt using **hardware master-slave timer chaining** (`TIM2` 16-bit Update `TRGO` clocking `TIM3` via `ITR1` external clock mode 1) at `72 MHz` with atomic rollover-safe double-read (`hi1 == hi2`). Result: **13.89 ns single-cycle resolution**, **59.65 s rollover**, **0% interrupt overhead**, and `< 0.05%` frame-to-frame timing jitter across 20,101 frames. See [docs/protocol.md](docs/protocol.md) for wire framing and timer register details.

---

## CI & Automated Boundary Verification (3 Jobs)

Every push runs three automated gates in [`.github/workflows/ci.yml`](.github/workflows/ci.yml):
1. **`firmware-build`**: `arm-none-eabi-gcc -O2 -Wall -Wextra -Werror` cross-compilation verifying zero warnings and binary outputs.
2. **`native-c-boundary-tests`**: Compiles the exact firmware files (`firmware/src/dsp_kernels.c` + `dsp_protocol.c`) on host GCC under `-Werror -fsanitize=address,undefined` and runs [`host/tests/test_kernels_and_proto.c`](host/tests/test_kernels_and_proto.c):
   - CRC-16/CCITT-FALSE standard vector (`"123456789" -> 0x29B1`)
   - Corrupted CRC rejection & instant recovery, repeated SOF0 resync, oversized length attack rejection
   - `NULL` pointer / zero-length / oversized frame clamping (verified overflow-free under ASan)
   - Unity DC steady-state convergence, `dsp_kernels_reset()` zero-memory isolation, full-scale square-wave saturation without signed wrap-around
   - Stopband `3260 Hz` rejection, `Q31 >> Q15` pole-sensitivity assertion, and `1000 Hz` / `5000 Hz` passband checks
3. **`host-python-tests`**: Verifies `firmware/inc/dsp_coeffs.h` matches `host/filter_specs.json` byte-for-byte (preventing hand-edit drift) plus zero-leakage two-tone bit-exact fixed-point regression.

---

## Quick Start

```bash
# 1. Build STM32F103 firmware (ARM GCC)
cd firmware && make clean && make

# 2. Run native C11 boundary & fault-injection tests (Linux / MinGW GCC)
gcc -O2 -g -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -Ifirmware/inc firmware/src/dsp_kernels.c firmware/src/dsp_protocol.c \
  host/tests/test_kernels_and_proto.c -lm -o test_dsp_c11 && ./test_dsp_c11

# 3. Run Python header-sync & bit-exact regression tests
cd host && python -m unittest discover -s tests -v

# 4. Flash & run live HIL benchmark (requires STM32F103C8T6 + ST-Link + CH340 USB-UART)
cd firmware && make flash
python host/hil_benchmark.py --port COM6 --data-dir <prepared_data_dir>
```

---

## Roadmap

- [x] **`v1.0.0`**: 8-mode STM32F103C8T6 fixed-point DSP HIL benchmark, Public Domain 48 kHz audio validation, debug-independent `TIM2->TIM3` profiler, ASan/UBSan C11 boundary test suite & GitHub Actions CI.
- [ ] **`v2.0.0` (Next)**:
  - Implement and benchmark **`48 kHz -> 16 kHz` 3× anti-aliasing decimation + real-time 16 kHz 241-tap FIR** on STM32F103 (closing the loop on the `v1.0.0` architecture recommendation).
  - Head-to-head on-chip benchmark against ARM official **`CMSIS-DSP`** (`arm_biquad_cascade_df1_q31` & `arm_fir_fast_q15`) for cycles, memory, and bit-exact accuracy.
