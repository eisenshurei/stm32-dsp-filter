"""PC-in-the-Loop (HIL) automated benchmark & bit-exact verification for STM32F103 DSP firmware."""

from __future__ import annotations

import argparse
import csv
import json
import math
import struct
import time
import wave
from pathlib import Path
import numpy as np
import serial
import serial.tools.list_ports

REPO_DIR = Path(__file__).resolve().parents[1]
SPEC_PATH = REPO_DIR / "host" / "filter_specs.json"
RESULTS_DIR = REPO_DIR / "results"
AUDIO_OUT_DIR = RESULTS_DIR / "audio_samples"

SOF_HOST = b"\x55\xAA"
SOF_MCU = b"\xAA\x55"

CMD_GET_INFO = 0x01
CMD_SET_MODE = 0x02
CMD_PROC_FRAME = 0x03

RSP_INFO = 0x81
RSP_MODE_ACK = 0x82
RSP_FRAME_OUT = 0x83
RSP_ERR = 0xFF

FRAME_SAMPLES = 128


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_req(cmd: int, payload: bytes = b"") -> bytes:
    body = struct.pack("<BH", cmd, len(payload)) + payload
    crc = crc16_ccitt(body)
    return SOF_HOST + body + struct.pack("<H", crc)


def read_exact(ser: serial.Serial, n: int, timeout_s: float = 2.0) -> bytes:
    buf = bytearray()
    deadline = time.perf_counter() + timeout_s
    while len(buf) < n:
        chunk = ser.read(n - len(buf))
        if chunk:
            buf.extend(chunk)
        elif time.perf_counter() > deadline:
            raise TimeoutError(f"Serial read timeout: expected {n} B, got {len(buf)} B")
    return bytes(buf)


def read_rsp(ser: serial.Serial, timeout_s: float = 2.0) -> tuple[int, bytes]:
    deadline = time.perf_counter() + timeout_s
    state = 0
    while True:
        b = ser.read(1)
        if not b:
            if time.perf_counter() > deadline:
                raise TimeoutError("Timed out waiting for MCU response SOF")
            continue
        v = b[0]
        if state == 0:
            if v == 0xAA:
                state = 1
        elif state == 1:
            if v == 0x55:
                break
            elif v != 0xAA:
                state = 0
    hdr = read_exact(ser, 3, timeout_s)
    rsp_type, pay_len = struct.unpack("<BH", hdr)
    rest = read_exact(ser, pay_len + 2, timeout_s)
    payload = rest[:pay_len]
    (crc_rx,) = struct.unpack("<H", rest[pay_len:])
    crc_calc = crc16_ccitt(hdr + payload)
    if crc_rx != crc_calc:
        raise ValueError(f"CRC mismatch: rx=0x{crc_rx:04X}, calc=0x{crc_calc:04X}")
    return rsp_type, payload


def detect_ch340_port() -> str:
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        if "CH340" in (p.description or "").upper() or "1A86:7523" in (p.hwid or "").upper():
            return p.device
    if ports:
        return ports[0].device
    raise RuntimeError("No serial COM port detected")


def write_wav_int16(path: Path, samples: np.ndarray, fs: int) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(fs)
        wf.writeframes(samples.astype("<i2").tobytes())


def snr_db(ref: np.ndarray, sig: np.ndarray) -> float:
    err = sig - ref
    return 10.0 * math.log10(float(np.sum(ref * ref)) / max(float(np.sum(err * err)), 1e-30))


def tone_drop_db(xn_d: np.ndarray, y_d: np.ndarray, fs: int, f0: int) -> float:
    n = len(xn_d)
    k0 = int(round(f0 * n / fs))
    t = np.arange(n, dtype=np.float64)
    w = np.exp(-2j * np.pi * k0 * t / n)
    return 20.0 * math.log10(abs(np.dot(xn_d, w)) / max(abs(np.dot(y_d, w)), 1e-30))


def eval_aligned_snr(x_d: np.ndarray, y_d: np.ndarray, delay: int) -> float:
    n = len(x_d)
    if delay == 0:
        return snr_db(x_d, y_d)
    return snr_db(x_d[: n - delay], y_d[delay:])


def run_mode(
    ser: serial.Serial,
    mode_id: int,
    xn_i16: np.ndarray,
    max_frames: int | None = None,
) -> dict:
    ser.reset_input_buffer()
    ser.write(build_req(CMD_SET_MODE, struct.pack("<B", mode_id)))
    rsp_type, pay = read_rsp(ser, timeout_s=2.0)
    if rsp_type != RSP_MODE_ACK or pay[0] != mode_id or pay[1] != 0:
        raise RuntimeError(f"SET_MODE({mode_id}) failed: rsp=0x{rsp_type:02X}, pay={pay.hex()}")

    total_frames = len(xn_i16) // FRAME_SAMPLES
    n_frames = total_frames if max_frames is None else min(total_frames, max_frames)
    out_samples = np.empty(n_frames * FRAME_SAMPLES, dtype="<i2")
    cycles_list = np.empty(n_frames, dtype=np.uint32)
    total_sat = 0
    crc_errs = 0

    t_start = time.perf_counter()
    for fidx in range(n_frames):
        chunk = xn_i16[fidx * FRAME_SAMPLES : (fidx + 1) * FRAME_SAMPLES]
        seq = fidx & 0xFFFF
        ser.write(build_req(CMD_PROC_FRAME, struct.pack("<H", seq) + chunk.tobytes()))
        try:
            rtype, rpay = read_rsp(ser, timeout_s=3.0)
        except ValueError:
            crc_errs += 1
            raise
        if rtype != RSP_FRAME_OUT or len(rpay) != 10 + FRAME_SAMPLES * 2:
            raise RuntimeError(f"Unexpected frame response: type=0x{rtype:02X}, len={len(rpay)}")
        rseq, rmode, _flags, rcyc, rsat = struct.unpack("<HBBIH", rpay[:10])
        if rseq != seq or rmode != mode_id:
            raise RuntimeError(f"Seq/mode mismatch at frame {fidx}: got seq={rseq}, mode={rmode}")
        cycles_list[fidx] = rcyc
        total_sat += rsat
        out_samples[fidx * FRAME_SAMPLES : (fidx + 1) * FRAME_SAMPLES] = np.frombuffer(rpay[10:], dtype="<i2")
    elapsed_s = time.perf_counter() - t_start

    return {
        "n_frames": n_frames,
        "n_samples": n_frames * FRAME_SAMPLES,
        "elapsed_s": elapsed_s,
        "out_i16": out_samples,
        "cycles_per_frame": cycles_list,
        "total_sat": total_sat,
        "crc_errs": crc_errs,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="STM32F103 DSP HIL automated benchmark.")
    parser.add_argument("--port", default=None, help="COM port (auto-detect CH340 if omitted)")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--spec", type=Path, default=SPEC_PATH)
    parser.add_argument("--data-dir", type=Path, required=True, help="Directory with prepared q15/f64/sim bin files")
    parser.add_argument("--out-dir", type=Path, default=RESULTS_DIR)
    parser.add_argument("--f32-fir-frames", type=int, default=200)
    parser.add_argument("--quick-frames", type=int, default=0)
    args = parser.parse_args()

    port = args.port or detect_ch340_port()
    meta = json.loads(args.spec.read_text(encoding="utf-8"))
    fs = int(meta["fs"])
    f0 = int(meta["f0"])
    d_iir_lp = int(meta["D_iir_lp"])
    d_fir_lp = int(meta["D_fir_lp"])
    d_fir_bs = int(meta["D_fir_bs"])

    mode_meta = [
        (0, "BYPASS",      "Pass-through Loopback",           None,                        0,        True),
        (1, "IIR_BS_F32",  "8-ord Bandstop IIR (float32)",    None,                        0,        True),
        (2, "IIR_BS_Q31",  "8-ord Bandstop IIR (Q31 DF-I)",   "sim_mode2_iir_bs_q31.bin",  0,        True),
        (3, "IIR_BS_Q15",  "8-ord Bandstop IIR (Q15 ctrl)",   "sim_mode3_iir_bs_q15.bin",  0,        True),
        (4, "IIR_LP_Q31",  "23-ord Lowpass IIR (Q31 12-SOS)", "sim_mode4_iir_lp_q31.bin",  d_iir_lp, True),
        (5, "FIR_LP_Q15",  "241-tap Lowpass FIR (Q15 sym)",   "sim_mode5_fir_lp_q15.bin",  d_fir_lp, True),
        (6, "FIR_LP_F32",  "241-tap Lowpass FIR (float32)",   None,                        d_fir_lp, False),
        (7, "FIR_BS_Q15",  "529-tap Bandstop FIR (Q15 sym)",  "sim_mode7_fir_bs_q15.bin",  d_fir_bs, True),
    ]

    data_dir = args.data_dir
    x_i16 = np.fromfile(data_dir / "x_clean_q15.bin", dtype="<i2")
    xn_i16 = np.fromfile(data_dir / "xn_noisy_q15.bin", dtype="<i2")
    ref_map = {
        1: np.fromfile(data_dir / "ref_iir_bs.f64", dtype="<f8"),
        2: np.fromfile(data_dir / "ref_iir_bs.f64", dtype="<f8"),
        3: np.fromfile(data_dir / "ref_iir_bs.f64", dtype="<f8"),
        4: np.fromfile(data_dir / "ref_iir_lp.f64", dtype="<f8"),
        5: np.fromfile(data_dir / "ref_fir_lp.f64", dtype="<f8"),
        6: np.fromfile(data_dir / "ref_fir_lp.f64", dtype="<f8"),
        7: np.fromfile(data_dir / "ref_fir_bs.f64", dtype="<f8"),
    }

    x_d = x_i16.astype(np.float64) / 32768.0
    xn_d = xn_i16.astype(np.float64) / 32768.0

    print(f"Opening {port} @ {args.baud} bps ...")
    ser = serial.Serial(port, args.baud, timeout=0.2)
    time.sleep(0.15)
    ser.reset_input_buffer()

    ser.write(build_req(CMD_GET_INFO))
    rtype, pay = read_rsp(ser, timeout_s=2.0)
    assert rtype == RSP_INFO and len(pay) == 12, f"Bad INFO rsp: {rtype}, {len(pay)}"
    ver_maj, ver_min, oled_ok, _act_mode, sysclk, frm_sz, mode_cnt = struct.unpack("<BBBBIHH", pay)
    budget_cyc_per_samp = sysclk / fs
    print(f"MCU Connected: FW v{ver_maj}.{ver_min}, SYSCLK={sysclk/1e6:.1f} MHz, "
          f"Frame={frm_sz} samp, Modes={mode_cnt}, OLED={'DETECTED' if oled_ok else 'ABSENT'}")
    print(f"Real-time budget @ {fs} Hz: {budget_cyc_per_samp:.1f} cycles/sample ({1e6/fs:.2f} us/sample)\n")

    # Fault-injection probe on live MCU: verify invalid mode rejection and bad-CRC drop recovery
    ser.write(build_req(CMD_SET_MODE, struct.pack("<B", 0xFE)))
    rt_bad, pay_bad = read_rsp(ser, timeout_s=1.0)
    assert rt_bad == RSP_MODE_ACK and pay_bad[1] == 1, f"Expected invalid mode status=1, got {pay_bad.hex()}"
    bad_crc_pkt = bytearray(build_req(CMD_GET_INFO))
    bad_crc_pkt[-1] ^= 0xFF
    ser.write(bytes(bad_crc_pkt))
    ser.write(build_req(CMD_GET_INFO))
    rt_rec, _ = read_rsp(ser, timeout_s=1.0)
    assert rt_rec == RSP_INFO, "MCU failed to recover after corrupted CRC frame"
    print("[Live MCU Fault-Injection Check] Invalid-mode rejection & CRC-error recovery: PASS\n")

    results: list[dict] = []
    audio_out_dir = args.out_dir / "audio_samples"
    audio_out_dir.mkdir(parents=True, exist_ok=True)
    total_frames_full = len(xn_i16) // FRAME_SAMPLES

    for mode_id, short_name, desc, sim_file, delay, full_audio in mode_meta:
        max_f = args.quick_frames if args.quick_frames > 0 else (None if full_audio else args.f32_fir_frames)
        print(f"[Mode {mode_id}] Running {short_name} ({f'FULL {total_frames_full} frames' if max_f is None else f'{max_f} frames'}) ...", flush=True)
        res = run_mode(ser, mode_id, xn_i16, max_frames=max_f)
        out_i16 = res["out_i16"]
        n_s = res["n_samples"]
        cyc_arr = res["cycles_per_frame"].astype(np.float64)
        cyc_mean_frame = float(np.mean(cyc_arr))
        cyc_p99_frame = float(np.percentile(cyc_arr, 99))
        cyc_max_frame = float(np.max(cyc_arr))
        cyc_per_samp = cyc_mean_frame / FRAME_SAMPLES
        cyc_max_samp = cyc_max_frame / FRAME_SAMPLES
        us_per_samp = cyc_per_samp / (sysclk / 1e6)
        cpu_pct = 100.0 * cyc_per_samp / budget_cyc_per_samp
        cpu_max_pct = 100.0 * cyc_max_samp / budget_cyc_per_samp
        rt_ok = cpu_max_pct < 100.0

        bit_exact_diff = None
        if mode_id == 0:
            bit_exact_diff = int(np.max(np.abs(out_i16.astype(np.int32) - xn_i16[:n_s].astype(np.int32))))
        elif sim_file is not None:
            sim_i16 = np.fromfile(data_dir / sim_file, dtype="<i2")[:n_s]
            bit_exact_diff = int(np.max(np.abs(out_i16.astype(np.int32) - sim_i16.astype(np.int32))))

        y_d = out_i16.astype(np.float64) / 32768.0
        drop_db = tone_drop_db(xn_d[:n_s], y_d, fs, f0)
        s_al = eval_aligned_snr(x_d[:n_s], y_d, delay)
        sqnr_vs_f64 = snr_db(ref_map[mode_id][:n_s], y_d) if mode_id in ref_map else None

        wav_name = None
        if full_audio and args.quick_frames == 0:
            wav_name = f"hw_mode{mode_id}_{short_name.lower()}.wav"
            write_wav_int16(audio_out_dir / wav_name, out_i16, fs)

        row = {
            "mode_id": mode_id,
            "short_name": short_name,
            "desc": desc,
            "frames": res["n_frames"],
            "samples": n_s,
            "hil_wall_s": round(res["elapsed_s"], 2),
            "cyc_per_frame_mean": round(cyc_mean_frame, 1),
            "cyc_per_frame_p99": round(cyc_p99_frame, 1),
            "cyc_per_frame_max": int(cyc_max_frame),
            "cyc_per_sample_mean": round(cyc_per_samp, 2),
            "cyc_per_sample_max": round(cyc_max_samp, 2),
            "us_per_sample": round(us_per_samp, 3),
            "cpu_pct_48k_mean": round(cpu_pct, 2),
            "cpu_pct_48k_max": round(cpu_max_pct, 2),
            "realtime_48k_ok": rt_ok,
            "sat_cnt": res["total_sat"],
            "crc_errs": res["crc_errs"],
            "bit_exact_max_lsb_diff": bit_exact_diff,
            "drop_3260hz_db": round(drop_db, 2),
            "snr_aligned_db": round(s_al, 2),
            "sqnr_vs_f64_db": round(sqnr_vs_f64, 2) if sqnr_vs_f64 is not None else None,
            "wav_file": wav_name,
        }
        results.append(row)
        print(
            f"   -> {cyc_per_samp:7.1f} cyc/s ({us_per_samp:6.2f} us) | "
            f"CPU@48k: {cpu_pct:6.2f}% (max {cpu_max_pct:6.2f}%) [{'PASS' if rt_ok else 'OVER'}] | "
            f"Drop: {drop_db:6.2f} dB | SNR: {s_al:5.2f} dB | "
            f"SQNR: {f'{sqnr_vs_f64:.2f} dB' if sqnr_vs_f64 is not None else '   N/A'} | "
            f"BitExactDiff: {bit_exact_diff} | Wall: {res['elapsed_s']:.1f}s"
        )

    if oled_ok:
        run_mode(ser, 2, xn_i16, max_frames=2)

    ser.close()

    m_by_id = {r["mode_id"]: r for r in results}
    sp_iir_bs = m_by_id[1]["cyc_per_sample_mean"] / m_by_id[2]["cyc_per_sample_mean"]
    sp_fir_lp = m_by_id[6]["cyc_per_sample_mean"] / m_by_id[5]["cyc_per_sample_mean"]
    print(f"\n=== KEY HARDWARE SPEEDUPS (STM32F103C8T6 @ {sysclk/1e6:.0f} MHz, NO FPU) ===")
    print(f"  8-ord BS IIR:   Q31 vs float32 = {sp_iir_bs:.2f}x faster ({m_by_id[1]['cpu_pct_48k_mean']:.1f}% -> {m_by_id[2]['cpu_pct_48k_mean']:.1f}% CPU)")
    print(f"  241-tap LP FIR: Q15 vs float32 = {sp_fir_lp:.2f}x faster ({m_by_id[6]['cpu_pct_48k_mean']:.1f}% -> {m_by_id[5]['cpu_pct_48k_mean']:.1f}% CPU)")

    if args.quick_frames > 0:
        return

    args.out_dir.mkdir(parents=True, exist_ok=True)
    payload_out = {
        "mcu": "STM32F103C8T6",
        "audio_source": meta.get("audio_source", ""),
        "sysclk_hz": sysclk,
        "fs_hz": fs,
        "f0_hz": f0,
        "oled_detected": bool(oled_ok),
        "live_fault_injection_pass": True,
        "speedup_iir_bs_q31_vs_f32": round(sp_iir_bs, 2),
        "speedup_fir_lp_q15_vs_f32": round(sp_fir_lp, 2),
        "modes": results,
    }
    (args.out_dir / "hw_hil_results.json").write_text(json.dumps(payload_out, indent=2), encoding="utf-8")

    csv_path = args.out_dir / "stm32_dsp_benchmark.csv"
    with csv_path.open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(results[0].keys()))
        w.writeheader()
        w.writerows(results)
    print(f"\nSaved JSON -> {args.out_dir / 'hw_hil_results.json'}")
    print(f"Saved CSV  -> {csv_path}")
    print(f"Saved WAVs -> {audio_out_dir}")


if __name__ == "__main__":
    main()
