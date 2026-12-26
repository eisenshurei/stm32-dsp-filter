"""Prepare Public Domain 48 kHz speech (LJ Speech LJ037-0171), inject 3260 Hz tone, and compute f64 golden refs."""

from __future__ import annotations

import argparse
import json
import math
import wave
from pathlib import Path
import numpy as np


def fft_resample_real(x: np.ndarray, fs_in: int, fs_out: int) -> np.ndarray:
    """Exact band-limited FFT zero-padding upsampling (fs_out >= fs_in)."""
    n_in = len(x)
    n_out = int(round(n_in * fs_out / fs_in))
    X = np.fft.rfft(x)
    Y = np.zeros(n_out // 2 + 1, dtype=np.complex128)
    n_copy = min(len(X), len(Y))
    Y[:n_copy] = X[:n_copy]
    if n_in % 2 == 0 and n_copy == len(X) and n_copy < len(Y):
        Y[n_copy - 1] *= 0.5
    y = np.fft.irfft(Y, n=n_out) * (n_out / n_in)
    return y


def filter_sos_f64(x: np.ndarray, sos: np.ndarray) -> tuple[np.ndarray, list[float]]:
    """Double-precision DF-I SOS cascade matching MATLAB filter() section-by-section."""
    sig = x.astype(np.float64, copy=True)
    n = len(sig)
    peaks: list[float] = []
    for r in sos:
        b0, b1, b2, _a0, a1, a2 = [float(v) for v in r]
        x1 = x2 = y1 = y2 = 0.0
        out = np.empty(n, dtype=np.float64)
        for i in range(n):
            x0 = float(sig[i])
            y0 = b0 * x0 + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2
            x2, x1 = x1, x0
            y2, y1 = y1, y0
            out[i] = y0
        sig = out
        peaks.append(float(np.max(np.abs(sig))))
    return sig, peaks


def filter_fir_f64(x: np.ndarray, h: np.ndarray) -> np.ndarray:
    """Double-precision causal FIR matching MATLAB filter(h, 1, x)."""
    return np.convolve(x.astype(np.float64), h.astype(np.float64), mode="full")[: len(x)]


def estimate_best_lag(y: np.ndarray, x: np.ndarray, max_lag: int = 200) -> int:
    best_lag = 0
    best_corr = -1e300
    n = len(x)
    for lag in range(0, max_lag + 1):
        c = float(np.dot(y[lag:], x[: n - lag]))
        if c > best_corr:
            best_corr = c
            best_lag = lag
    return best_lag


def write_wav_int16(path: Path, samples: np.ndarray, fs: int) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(fs)
        wf.writeframes(samples.astype("<i2").tobytes())


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--raw-wav", type=Path, required=True, help="Public domain input WAV (e.g. LJ037-0171.wav)")
    parser.add_argument("--coeff-source", type=Path, required=True, help="JSON containing filter design coefficients")
    parser.add_argument("--spec-out", type=Path, required=True, help="Clean output filter_specs.json inside repo")
    parser.add_argument("--clean-wav-out", type=Path, required=True, help="Output 48 kHz clean WAV inside repo")
    parser.add_argument("--work-dir", type=Path, required=True, help="Working directory for binary HIL intermediates")
    args = parser.parse_args()

    src = json.loads(args.coeff_source.read_text(encoding="utf-8"))
    fs = int(src["fs"])
    f0 = int(src["f0"])
    sos_lp = np.array(src["sos_lp_bal"], dtype=np.float64)
    sos_bs = np.array(src["sos_bs_bal"], dtype=np.float64)
    h_lp = np.array(src["h_fir_lp"], dtype=np.float64)
    h_bs = np.array(src["h_fir_bs"], dtype=np.float64)

    with wave.open(str(args.raw_wav), "rb") as wf:
        assert wf.getnchannels() == 1 and wf.getsampwidth() == 2
        fs_raw = wf.getframerate()
        x_raw = np.frombuffer(wf.readframes(wf.getnframes()), dtype="<i2").astype(np.float64) / 32768.0

    # High-precision band-limited upsampling to 48 kHz and trim to exact multiple of 128 samples
    x_48k = fft_resample_real(x_raw, fs_raw, fs)
    frame_len = 128
    N = (len(x_48k) // frame_len) * frame_len
    x = x_48k[:N]

    # Inject 3260 Hz single-tone interference at exact 16.00 dB input SNR
    target_snr_db = 16.0
    t = np.arange(N, dtype=np.float64) / fs
    p_speech = float(np.mean(x * x))
    p_tone = p_speech / (10.0 ** (target_snr_db / 10.0))
    amp = math.sqrt(2.0 * p_tone)
    xn = x + amp * np.sin(2.0 * np.pi * f0 * t)

    # Scale with 1.4 dB headroom (peak = 0.85 full-scale)
    pcm_scale = 0.85 / float(np.max(np.abs(xn)))
    x_q15 = np.clip(np.rint(x * pcm_scale * 32768.0), -32768, 32767).astype("<i2")
    xn_q15 = np.clip(np.rint(xn * pcm_scale * 32768.0), -32768, 32767).astype("<i2")

    write_wav_int16(args.clean_wav_out, x_q15, fs)

    x_ref_d = x_q15.astype(np.float64) / 32768.0
    xn_in_d = xn_q15.astype(np.float64) / 32768.0
    snr_actual = 10.0 * math.log10(float(np.sum(x_ref_d ** 2)) / float(np.sum((xn_in_d - x_ref_d) ** 2)))
    print(f"Prepared Public Domain LJ037-0171 ({fs_raw} -> {fs} Hz): N={N} ({N // frame_len} frames, {N / fs:.2f} s), SNR_in={snr_actual:.2f} dB")

    y_iir_lp_ref, lp_peaks = filter_sos_f64(xn_in_d, sos_lp)
    y_iir_bs_ref, bs_peaks = filter_sos_f64(xn_in_d, sos_bs)
    y_fir_lp_ref = filter_fir_f64(xn_in_d, h_lp)
    y_fir_bs_ref = filter_fir_f64(xn_in_d, h_bs)
    d_iir_lp = estimate_best_lag(y_iir_lp_ref, x_ref_d, max_lag=200)

    print(
        f"Stage peaks: LP SOS max={max(lp_peaks):.4f}, BS SOS max={max(bs_peaks):.4f}, "
        f"FIR LP={np.max(np.abs(y_fir_lp_ref)):.4f}, FIR BS={np.max(np.abs(y_fir_bs_ref)):.4f}, D_iir_lp={d_iir_lp}"
    )

    spec = {
        "audio_source": "LJ Speech Dataset v1.1 (LJ037-0171.wav, Public Domain), band-limited resampled 22050 -> 48000 Hz",
        "fs": fs,
        "f0": f0,
        "N": N,
        "snr_in_db": round(snr_actual, 3),
        "fp_lp": src["fp_lp"],
        "fst_lp": src["fst_lp"],
        "Nord_lp": src["Nord_lp"],
        "fp_bs": src["fp_bs"],
        "fst_bs": src["fst_bs"],
        "Nord_bs": src["Nord_bs"],
        "L_fir_lp": src["L_fir_lp"],
        "D_fir_lp": src["D_fir_lp"],
        "L_fir_bs": src["L_fir_bs"],
        "D_fir_bs": src["D_fir_bs"],
        "D_iir_lp": d_iir_lp,
        "sos_lp_bal": src["sos_lp_bal"],
        "sos_bs_bal": src["sos_bs_bal"],
        "h_fir_lp": src["h_fir_lp"],
        "h_fir_bs": src["h_fir_bs"],
        "lp_stage_peaks": [round(v, 5) for v in lp_peaks],
        "bs_stage_peaks": [round(v, 5) for v in bs_peaks],
    }
    args.spec_out.parent.mkdir(parents=True, exist_ok=True)
    args.spec_out.write_text(json.dumps(spec, indent=2) + "\n", encoding="utf-8")

    args.work_dir.mkdir(parents=True, exist_ok=True)
    x_q15.tofile(args.work_dir / "x_clean_q15.bin")
    xn_q15.tofile(args.work_dir / "xn_noisy_q15.bin")
    y_iir_lp_ref.astype("<f8").tofile(args.work_dir / "ref_iir_lp.f64")
    y_iir_bs_ref.astype("<f8").tofile(args.work_dir / "ref_iir_bs.f64")
    y_fir_lp_ref.astype("<f8").tofile(args.work_dir / "ref_fir_lp.f64")
    y_fir_bs_ref.astype("<f8").tofile(args.work_dir / "ref_fir_bs.f64")
    print(f"Saved clean spec -> {args.spec_out}")
    print(f"Saved clean WAV  -> {args.clean_wav_out}")


if __name__ == "__main__":
    main()
