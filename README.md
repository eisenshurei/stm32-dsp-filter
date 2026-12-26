# STM32F103 Real-Time Fixed-Point Voice DSP & HIL Verification (`v2.0.0`)

[![CI](https://github.com/eisenshurei/stm32-dsp-filter/actions/workflows/ci.yml/badge.svg)](https://github.com/eisenshurei/stm32-dsp-filter/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![CMSIS-DSP](https://img.shields.io/badge/CMSIS--DSP-v1.16.2%20(Apache--2.0)-0091BD.svg)](firmware/lib/CMSIS_DSP/LICENSE)
[![MCU](https://img.shields.io/badge/MCU-STM32F103C8T6%20%40%2072MHz%20(No%20FPU)-00599C.svg)]()

Hardware-in-the-Loop (HIL) fixed-point audio DSP benchmark, **ARM official `CMSIS-DSP` head-to-head comparison**, and **multi-rate `48 kHz -> 16 kHz` architecture optimization** on a low-cost **STM32F103C8T6** (ARM Cortex-M3 @ 72 MHz, **no hardware FPU, no SIMD**, 64 KB Flash / 20 KB RAM).

Built in two iterative releases (`v1.0.0 -> v2.0.0`), this repository demonstrates an end-to-end embedded DSP engineering loop (**constraint definition -> golden-model & boundary verification -> real-silicon bottleneck resolution**):
1. **Real-time feasibility (`v1.0.0`)**: Software `float32` vs. hand-tuned `Q31`/`Q15` fixed-point (**`9.28×`–`16.21×`** speedup measured on-chip via debug-independent hardware-chained 32-bit `TIM2 -> TIM3` @ 72 MHz).
2. **High-Q pole sensitivity (`v1.0.0`)**: Quantified on silicon why narrowband bandstop IIR (`max|p| = 0.9882`) suffers a **`22.1 dB` notch-depth collapse** and **`25.1 dB` SQNR loss** in `Q15`, and how `Q31` DF-I + 64-bit MAC (`SMULL`/`SMLAL`) eliminates it (`109.54 dB` notch, `79.36 dB` SQNR).
3. **Head-to-head vs. official ARM `CMSIS-DSP v1.16.2` (`v2.0.0`)**:
   - **241-tap linear-phase LP FIR (`Q15`)**: Hand-tuned symmetric-folded FIR is **`2.00×` faster** (`1,949.6` vs. `3,903.6 cyc/s`), cuts coefficient Flash LUT by **`50%`** (`242 B` vs. `484 B`), and gains **`+3.66 dB` SQNR** (`75.21` vs. `71.55 dB`, `+0.5 LSB` rounding vs. truncation) on Cortex-M3 without SIMD.
   - **8-ord Bandstop IIR (`Q31`)**: Official `arm_biquad_cascade_df1_q31` is **`13.6%` faster** (`292.3` vs. `338.2 cyc/s`) because it omits per-sample 64-bit saturation guards and overflow telemetry—exposing an honest speed-vs-safety trade-off.
4. **Multi-rate `48 kHz -> 16 kHz` closed-loop bottleneck resolution (`v2.0.0`)**: Cascading a 67-tap `3×` streaming anti-aliasing decimator (`-63.1 dB` at `8 kHz` Nyquist, `-91.3 dB` at `10 kHz`) before `16 kHz` linear-phase FIR drops:
   - **241-tap LP FIR**: `130.0% CPU` [OVER] -> **`59.2% CPU` [PASS]** (**`2.20×` reduction**), while deepening `3260 Hz` stopband rejection by **`+14.8 dB`** (`55.86 -> 70.64 dB`).
   - **Equivalent-spec linear-phase BS FIR**: `281.8% CPU` [OVER] (529 taps @ 48 kHz) -> **`47.5% CPU` [PASS]** (177 taps @ 16 kHz, **`5.93×` system CPU reduction**), preserving `0–5 kHz` wideband speech (`22.78 dB` aligned SNR, `-58.62 dB` @ 3260 Hz).

---

## Architecture & Multi-Rate HIL Verification Loop

```text
[Host Python HIL Driver]                              [STM32F103C8T6 @ 72 MHz, Cortex-M3]
1. Public Domain 48 kHz speech (LJ037-0171)           1. USART1 @ 921,600 bps
   + 3260 Hz single-tone interference (SNR 16.0 dB)      DMA1_Ch5 Circular RX Ring (1024 B)
2. Binary frame [55 AA|CMD|LEN|128 or 126 PCM|CRC16]->2. CRC-16/CCITT-FALSE parser & 12-mode router
                                                      3. Hardware 32-bit TIM2->TIM3 (72 MHz, 13.89 ns)
                                                         strictly brackets dsp_kernels_process_ex()
                                                         - Modes 0..7 : Hand-tuned Q31/Q15/f32 (1:1)
                                                         - Modes 8..9 : Official ARM CMSIS-DSP v1.16.2
                                                         - Modes 10..11: 48->16 kHz Decim3 + 16k FIR (3:1)
3. Verify CRC-16, exact 0 LSB match vs C/Py sim  <--- 4. DMA1_Ch4 TX [AA 55|RSP|Cycles|Sat|PCM|CRC16]
4. Export 48k & 16k HW WAVs + CSV + 300 DPI figs      5. Auto-detected 0.96" OLED telemetry (PB8/PB9)
```

- **Firmware footprint (`v2.0`)** (`arm-none-eabi-gcc 15.2.1 -O2 -Wall -Wextra -Werror`, 0 warnings): **Flash `16,956 B` (25.87%) / RAM `11,256 B` (54.96%)** (`+2,576 B` Flash / `+2,232 B` RAM over `v1.0.0` for all CMSIS-DSP + multi-rate modes combined).
- **Public Domain audio asset**: Resampled from [LJ Speech Dataset v1.1](https://keithito.com/LJ-Speech-Dataset/) (`LJ037-0171.wav`, Public Domain) `22,050 Hz -> 48,000 Hz`, 7.58 s (`363,904` samples), zero personal voice data.

---

## Real STM32F103C8T6 Hardware Benchmark Results (`v2.0.0`)

> Full 12-mode run: **31,563 frames / 4,033,920 input samples**, **`0` CRC errors**, **`0` dropped frames**, **`0` saturation overflows**, **`0 LSB`** max deviation across ALL 10 fixed-point, CMSIS-DSP, and multi-rate modes vs. bit-exact golden models. Live fault-injection probe (invalid mode `0xFE` + flipped CRC recovery): **PASS**.

| Mode | Algorithm & Numeric Format | Out Rate | Cycles / 48k In (`TIM2->TIM3`) | System CPU (Mean / Max) | Real-Time | 3260 Hz Drop (dB) | Aligned SNR (dB) | SQNR vs f64 (dB) | HW vs Sim | Audible Hardware WAV |
|---:|---|---:|---:|---:|---|---:|---:|---:|---:|---|
| `0` | `BYPASS` Loopback | 48 kHz | `23.2` | `1.54% / 1.54%` | PASS | `0.00` | `16.00` | — | `0 LSB` | [hw_mode0_bypass.wav](results/audio_samples/hw_mode0_bypass.wav) |
| `1` | 8-ord BS SOS IIR (`float32` soft-FP) | 48 kHz | `3,139.7` | `209.31% / 210.20%` | **OVER** | `108.49` | `11.48` | `79.36` | soft-FP | [hw_mode1_iir_bs_f32.wav](results/audio_samples/hw_mode1_iir_bs_f32.wav) |
| `2` | **8-ord BS SOS IIR (`Q31` DF-I, hand)** | 48 kHz | **`338.2`** | **`22.55% / 22.55%`** | **PASS** | **`109.54`** | **`11.48`** | **`79.36`** | **`0 LSB`** | [hw_mode2_iir_bs_q31.wav](results/audio_samples/hw_mode2_iir_bs_q31.wav) |
| `3` | 8-ord BS SOS IIR (`Q15` ctrl) | 48 kHz | `187.1` | `12.47% / 12.49%` | PASS | `87.45` | `11.48` | `54.23` | `0 LSB` | [hw_mode3_iir_bs_q15.wav](results/audio_samples/hw_mode3_iir_bs_q15.wav) |
| `4` | 23-ord LP SOS IIR (`Q31` 12-SOS) | 48 kHz | `951.5` | `63.44% / 63.45%` | PASS | `46.41` | `7.58` | `78.74` | `0 LSB` | [hw_mode4_iir_lp_q31.wav](results/audio_samples/hw_mode4_iir_lp_q31.wav) |
| `5` | 241-tap LP FIR (`Q15` sym, hand) | 48 kHz | `1,949.6` | `129.98% / 129.98%` | **OVER** | `55.86` | `8.80` | `75.21` | `0 LSB` | [hw_mode5_fir_lp_q15.wav](results/audio_samples/hw_mode5_fir_lp_q15.wav) |
| `6` | 241-tap LP FIR (`float32`, 200 frm) | 48 kHz | `31,599.9` | `2106.66% / 2120.71%` | **OVER** | `52.68` | `7.78` | `82.71` | soft-FP | — |
| `7` | 529-tap BS FIR (`Q15` sym, 48k) | 48 kHz | `4,226.6` | `281.78% / 281.79%` | **OVER** | `59.07` | `23.09` | `73.03` | `0 LSB` | [hw_mode7_fir_bs_q15.wav](results/audio_samples/hw_mode7_fir_bs_q15.wav) |
| `8` | **8-ord BS IIR (`CMSIS-DSP` Q31)** | 48 kHz | **`292.3`** | **`19.49% / 19.49%`** | **PASS** | **`109.56`** | `11.48` | `79.36` | **`0 LSB`** | *(<=1 LSB vs M2)* |
| `9` | 241-tap LP FIR (`CMSIS-DSP` fast15) | 48 kHz | `3,903.6` | `260.24% / 260.25%` | **OVER** | `55.85` | `8.80` | `71.55` | `0 LSB` | *(<=1 LSB vs M5)* |
| `10` | **48->16k Decim3 + 241t LP FIR (`Q15`)** | 16 kHz | **`888.2`** | **`59.21% / 59.21%`** | **PASS (v2)** | **`70.64`** | `12.30` | `73.49` | **`0 LSB`** | [hw_mode10_dec3_firlp241.wav](results/audio_samples/hw_mode10_dec3_firlp241.wav) |
| `11` | **48->16k Decim3 + 177t BS FIR (`Q15`)** | 16 kHz | **`712.7`** | **`47.52% / 47.53%`** | **PASS (v2)** | **`58.62`** | **`22.78`** | `72.12` | **`0 LSB`** | [hw_mode11_dec3_firbs177.wav](results/audio_samples/hw_mode11_dec3_firbs177.wav) |

- **Clean Reference Audio**: [clean_ljspeech_48k.wav](results/audio_samples/clean_ljspeech_48k.wav) | **Structured Data**: [stm32_dsp_benchmark.csv](results/stm32_dsp_benchmark.csv) | **Full Report (ZH)**: [docs/benchmark_report.md](docs/benchmark_report.md)

### Hardware Charts (300 DPI)

![v2.0 CMSIS-DSP Head-to-Head & Multi-Rate 48->16 kHz Closed-Loop Results](results/figures/fig3_v2_multirate_and_cmsis.png)

![STM32F103 Full 11-Mode CPU & Precision Trade-off](results/figures/fig1_stm32_cpu_speedup.png)

![STM32F103 48 kHz Real Output Spectra & Q31 vs Q15 Notch Zoom](results/figures/fig2_stm32_hw_spectra.png)

---

## CI & Automated Boundary Verification (3 Jobs)

Every push runs three automated gates in [`.github/workflows/ci.yml`](.github/workflows/ci.yml):
1. **`firmware-build`**: `arm-none-eabi-gcc -O2 -Wall -Wextra -Werror` cross-compilation including vendored official ARM `CMSIS-DSP v1.16.2` sources (zero warnings enforced).
2. **`native-c-boundary-tests`**: Compiles the exact firmware files (`dsp_kernels.c` + `dsp_protocol.c` + `CMSIS-DSP` C sources) on host GCC under `-Werror -fsanitize=address,undefined` and runs [`host/tests/test_kernels_and_proto.c`](host/tests/test_kernels_and_proto.c):
   - CRC-16/CCITT-FALSE standard vector (`"123456789" -> 0x29B1`), flipped CRC drop & recovery, oversized header attack rejection
   - `NULL` pointer / zero-length / oversized frame clamping, DC convergence, reset memory wipe, full-scale saturation without wrap-around
   - **CMSIS-DSP parity**: asserts `<= 1 LSB` max deviation between Modes `2 vs 8` and Modes `5 vs 9` (verifying zero delay skew on even-padded `arm_fir_fast_q15`)
   - **Multi-rate anti-aliasing & streaming continuity**: asserts `10 kHz` out-of-band tone (`> 8 kHz` Nyquist of 16 kHz) is suppressed `> 65 dB` and `3 × 128` non-multiple-of-3 streaming matches `4 × 96` chunking **bit-for-bit (`0 LSB`)**
3. **`host-python-tests`**: Verifies `firmware/inc/dsp_coeffs.h` matches `host/filter_specs.json` byte-for-byte plus two-tone fixed-point, CMSIS parity, and `10 kHz` anti-aliasing regression.

---

## Quick Start

```bash
# 1. Build STM32F103 v2.0 firmware (ARM GCC)
cd firmware && make clean && make

# 2. Run native C11 boundary, CMSIS-DSP parity & multi-rate tests (GCC ASan/UBSan)
gcc -O2 -g -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -DDISABLEFLOAT16 \
  -Ifirmware/inc -Ifirmware/lib/CMSIS_DSP/Include \
  firmware/src/dsp_kernels.c firmware/src/dsp_protocol.c \
  firmware/lib/CMSIS_DSP/Source/FilteringFunctions/arm_biquad_cascade_df1_init_q31.c \
  firmware/lib/CMSIS_DSP/Source/FilteringFunctions/arm_biquad_cascade_df1_q31.c \
  firmware/lib/CMSIS_DSP/Source/FilteringFunctions/arm_fir_init_q15.c \
  firmware/lib/CMSIS_DSP/Source/FilteringFunctions/arm_fir_fast_q15.c \
  host/tests/test_kernels_and_proto.c -lm -o test_dsp_c11 && ./test_dsp_c11

# 3. Run Python header-sync & multi-rate regression tests
cd host && python -m unittest discover -s tests -v

# 4. Bootstrap golden data directly from committed WAVs & run live 12-mode HIL benchmark
python host/gen_coeffs_and_sim.py --from-wavs --data-dir ./tmp_data
cd firmware && make flash
python host/hil_benchmark.py --port COM6 --data-dir ./tmp_data
```

---

## Release History

- **`v1.0.0`**: 8-mode STM32F103C8T6 fixed-point DSP HIL benchmark, Public Domain 48 kHz audio validation, debug-independent `TIM2->TIM3` profiler, ASan/UBSan C11 boundary test suite & GitHub Actions CI.
- **`v2.0.0`**:
  - Integrated official ARM `CMSIS-DSP v1.16.2` (Apache-2.0) for head-to-head on-chip Cortex-M3 benchmarking (`arm_biquad_cascade_df1_q31` & `arm_fir_fast_q15` vs. hand-tuned kernels).
  - Implemented streaming **`48 kHz -> 16 kHz` 3× anti-aliasing decimation + real-time 16 kHz linear-phase FIR** (Modes `10` & `11`), bringing `130.0%` / `281.8%` overloaded FIRs down to `59.2%` / `47.5%` CPU [PASS] with `0 LSB` hardware parity.
  - Extended backward-compatible binary protocol for variable multi-rate frame sizes and expanded CI with CMSIS parity, `10 kHz` aliasing suppression, and non-multiple-of-3 streaming tests.

## Third-Party Licenses

- Official ARM `CMSIS-DSP v1.16.2` excerpts in [`firmware/lib/CMSIS_DSP/`](firmware/lib/CMSIS_DSP/) are licensed under the **Apache License 2.0** ([`LICENSE`](firmware/lib/CMSIS_DSP/LICENSE)).
- Test speech clip resampled from **LJ Speech Dataset v1.1** (`LJ037-0171.wav`, Public Domain).
