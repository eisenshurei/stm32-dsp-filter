# Binary HIL Frame Protocol & 32-bit Hardware Profiler Spec

## 1. UART Transport Layer

- **Peripheral**: `USART1` (`PA9` TX / `PA10` RX) @ **921,600 bps**, 8N1
- **RX Path**: `DMA1_Channel5` in **Circular Mode** into a 1024-byte power-of-two ring buffer (zero byte drops at full line rate)
- **TX Path**: `DMA1_Channel4` in **Normal Mode** (non-blocking transfer; waits on `TC` before starting next frame)
- **Integrity**: **CRC-16/CCITT-FALSE** (`poly = 0x1021`, `init = 0xFFFF`, standard check `"123456789" -> 0x29B1`), computed over `[CMD/RSP | LEN_L | LEN_H | PAYLOAD...]`

## 2. Frame Layout (Little-Endian)

### Host -> MCU Request
```text
+------+------+-----+-------+-------+---------------+-------+-------+
| 0x55 | 0xAA | CMD | LEN_L | LEN_H | PAYLOAD (0..N)| CRC_L | CRC_H |
+------+------+-----+-------+-------+---------------+-------+-------+
```

| CMD | Name | Payload | Description |
|---|---|---|---|
| `0x01` | `GET_INFO` | 0 B | Query firmware version, `SYSCLK`, frame size, mode count, OLED presence |
| `0x02` | `SET_MODE` | 1 B (`mode_id`) | Switch active DSP mode (`0..7`) and reset all filter delay lines |
| `0x03` | `PROC_FRAME` | `2 + 256` B (`seq_u16` + 128 × `int16_t` PCM) | Run active DSP kernel on 128 PCM samples and profile exact cycle count |

### MCU -> Host Response
```text
+------+------+-----+-------+-------+---------------+-------+-------+
| 0xAA | 0x55 | RSP | LEN_L | LEN_H | PAYLOAD (0..N)| CRC_L | CRC_H |
+------+------+-----+-------+-------+---------------+-------+-------+
```

| RSP | Name | Payload | Description |
|---|---|---|---|
| `0x81` | `RSP_INFO` | 12 B (`ver_maj`, `ver_min`, `oled`, `mode`, `sysclk_u32`, `frame_u16`, `modes_u16`) | Device telemetry |
| `0x82` | `RSP_MODE_ACK` | 4 B (`active_mode`, `status`, `0`, `0`) | `status = 0` OK, `1` invalid mode rejected |
| `0x83` | `RSP_FRAME_OUT` | `10 + 256` B (`seq_u16`, `mode_u8`, `sat_flag_u8`, `cycles_u32`, `sat_cnt_u16`, 128 × `int16_t` PCM) | Filtered frame + exact hardware cycles + saturation count |
| `0xFF` | `RSP_ERR` | 2 B (`cmd`, `0xEE`) | Unknown command or invalid length |

## 3. Debug-Independent 32-bit Hardware Cycle Profiler (`TIM2 -> TIM3`)

Why not `DWT->CYCCNT`?
- On Cortex-M3 (`STM32F103`), `DWT->CYCCNT` requires active `CoreDebug->DEMCR.TRCENA` trace clock support; on standalone boards without an active SWD trace session (or on clone silicon), `DWT->CYCCNT` can silently read `0`.

Our replacement (`v1.1+`):
- **`TIM2` (Master, lower 16 bits)**: `PSC = 0`, `ARR = 0xFFFF`, `CR2.MMS = 010` (Update event -> `TRGO`), running at `72 MHz` (`2 × APB1`).
- **`TIM3` (Slave, upper 16 bits)**: `PSC = 0`, `ARR = 0xFFFF`, `SMCR.SMS = 111` (External Clock Mode 1), `SMCR.TS = 001` (`ITR1 = TIM2`).
- **Atomic Read**: Double-read `TIM3->CNT` around `TIM2->CNT` until `hi1 == hi2` to eliminate 16-bit rollover race conditions.
- **Specs**: **13.89 ns resolution** (1 CPU clock), **59.65 s rollover period**, **0% interrupt overhead**, strictly bracketing `dsp_kernels_process()` (UART DMA and OLED I2C updates occur outside the timed window).
