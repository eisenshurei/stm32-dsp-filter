"""Generate fixed-point C header (dsp_coeffs.h) from filter_specs.json and run bit-exact offline simulation."""

from __future__ import annotations

import argparse
import json
import math
import wave
from pathlib import Path
import numpy as np

REPO_DIR = Path(__file__).resolve().parents[1]
SPEC_PATH = REPO_DIR / "host" / "filter_specs.json"
FW_INC_DIR = REPO_DIR / "firmware" / "inc"


def quantize_sos_q31(sos: np.ndarray) -> tuple[int, list[list[int]]]:
    """Quantize SOS rows [b0, b1, b2, 1, a1, a2] to Q(31-shift) with negated a1, a2."""
    max_c = float(np.max(np.abs(sos[:, [0, 1, 2, 4, 5]])))
    shift = 0
    while max_c >= (1 << shift) * 0.9999:
        shift += 1
    scale = float(1 << (31 - shift))
    rows: list[list[int]] = []
    for r in sos:
        b0 = int(round(float(r[0]) * scale))
        b1 = int(round(float(r[1]) * scale))
        b2 = int(round(float(r[2]) * scale))
        na1 = int(round(float(-r[4]) * scale))
        na2 = int(round(float(-r[5]) * scale))
        rows.append([b0, b1, b2, na1, na2])
    return shift, rows


def quantize_sos_q15(sos: np.ndarray) -> tuple[int, list[list[int]]]:
    """Quantize SOS rows [b0, b1, b2, 1, a1, a2] to Q(15-shift) with negated a1, a2."""
    max_c = float(np.max(np.abs(sos[:, [0, 1, 2, 4, 5]])))
    shift = 0
    while max_c >= (1 << shift) * 0.999:
        shift += 1
    scale = float(1 << (15 - shift))
    rows: list[list[int]] = []
    for r in sos:
        b0 = int(round(float(r[0]) * scale))
        b1 = int(round(float(r[1]) * scale))
        b2 = int(round(float(r[2]) * scale))
        na1 = int(round(float(-r[4]) * scale))
        na2 = int(round(float(-r[5]) * scale))
        rows.append([b0, b1, b2, na1, na2])
    return shift, rows


def quantize_fir_q15(h: np.ndarray) -> tuple[int, list[int]]:
    """Quantize symmetric odd-length FIR h[0..L-1] to Q15 int16 half-array h[0..M]."""
    L = len(h)
    assert L % 2 == 1, f"Expected odd-length symmetric FIR, got L={L}"
    M = (L - 1) // 2
    max_h = float(np.max(np.abs(h)))
    assert max_h < 0.9999, f"FIR coeff exceeds Q15 range: {max_h}"
    half = [int(round(float(h[k]) * 32768.0)) for k in range(M + 1)]
    return L, half


def make_cmsis_fir_q15_coeffs(L: int, half: list[int]) -> list[int]:
    """Build even-length time-reversed Q15 FIR array for CMSIS-DSP arm_fir_fast_q15.

    arm_fir_fast_q15 processes pairs of taps (tapCnt = numTaps >> 1) and computes
    sum_{k=0}^{numTaps-1} pState[k] * pCoeffs[k] where pState[numTaps-1] is x[n].
    For odd-length symmetric FIR b[0..L-1], prepend a leading 0 so pCoeffs[0]=0
    multiplies x[n-L] and pCoeffs[L]=b[0] multiplies x[n] with zero extra delay.
    """
    full = half + half[:-1][::-1]
    assert len(full) == L
    rev = full[::-1]
    if L % 2 == 1:
        return [0] + rev
    return rev


def filter_sos_f64(x: np.ndarray, sos: np.ndarray) -> np.ndarray:
    sig = x.astype(np.float64, copy=True)
    n = len(sig)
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
    return sig


def filter_fir_f64(x: np.ndarray, h: np.ndarray) -> np.ndarray:
    return np.convolve(x.astype(np.float64), h.astype(np.float64), mode="full")[: len(x)]


def sim_sos_q31(xn_i16: np.ndarray, shift: int, coeffs: list[list[int]]) -> tuple[np.ndarray, int]:
    """Bit-exact Python equivalent of hand-tuned C biquad DF-I Q31 cascade (with rounding + sat)."""
    n = len(xn_i16)
    rshift = 31 - shift
    rnd = 1 << (rshift - 1)
    sig = xn_i16.astype(np.int64) << 16
    sat_cnt = 0
    for b0, b1, b2, na1, na2 in coeffs:
        x1 = x2 = y1 = y2 = 0
        out = np.empty(n, dtype=np.int64)
        for i in range(n):
            x0 = int(sig[i])
            acc = b0 * x0 + b1 * x1 + b2 * x2 + na1 * y1 + na2 * y2
            y64 = (acc + rnd) >> rshift
            if y64 > 2147483647:
                y0 = 2147483647
                sat_cnt += 1
            elif y64 < -2147483648:
                y0 = -2147483648
                sat_cnt += 1
            else:
                y0 = y64
            x2, x1 = x1, x0
            y2, y1 = y1, y0
            out[i] = y0
        sig = out
    y_i16 = np.empty(n, dtype=np.int16)
    for i in range(n):
        v = (int(sig[i]) + 32768) >> 16
        if v > 32767:
            v = 32767
            sat_cnt += 1
        elif v < -32768:
            v = -32768
            sat_cnt += 1
        y_i16[i] = v
    return y_i16, sat_cnt


def sim_cmsis_sos_q31(xn_i16: np.ndarray, shift: int, coeffs: list[list[int]]) -> tuple[np.ndarray, int]:
    """Bit-exact Python equivalent of CMSIS-DSP arm_biquad_cascade_df1_q31 (truncation shift)."""
    n = len(xn_i16)
    rshift = 31 - shift
    sig = xn_i16.astype(np.int64) << 16
    sat_cnt = 0
    for b0, b1, b2, na1, na2 in coeffs:
        x1 = x2 = y1 = y2 = 0
        out = np.empty(n, dtype=np.int64)
        for i in range(n):
            x0 = int(sig[i])
            acc = b0 * x0 + b1 * x1 + b2 * x2 + na1 * y1 + na2 * y2
            y0 = int(np.int32(acc >> rshift))
            x2, x1 = x1, x0
            y2, y1 = y1, y0
            out[i] = y0
        sig = out
    y_i16 = np.empty(n, dtype=np.int16)
    for i in range(n):
        v = (int(sig[i]) + 32768) >> 16
        if v > 32767:
            v = 32767
            sat_cnt += 1
        elif v < -32768:
            v = -32768
            sat_cnt += 1
        y_i16[i] = v
    return y_i16, sat_cnt


def sim_sos_q15(xn_i16: np.ndarray, shift: int, coeffs: list[list[int]]) -> tuple[np.ndarray, int]:
    """Bit-exact Python equivalent of C biquad DF-I Q15 cascade (control group)."""
    n = len(xn_i16)
    rshift = 15 - shift
    rnd = 1 << (rshift - 1)
    sig = xn_i16.astype(np.int64)
    sat_cnt = 0
    for b0, b1, b2, na1, na2 in coeffs:
        x1 = x2 = y1 = y2 = 0
        out = np.empty(n, dtype=np.int64)
        for i in range(n):
            x0 = int(sig[i])
            acc = b0 * x0 + b1 * x1 + b2 * x2 + na1 * y1 + na2 * y2
            y32 = (acc + rnd) >> rshift
            if y32 > 32767:
                y0 = 32767
                sat_cnt += 1
            elif y32 < -32768:
                y0 = -32768
                sat_cnt += 1
            else:
                y0 = y32
            x2, x1 = x1, x0
            y2, y1 = y1, y0
            out[i] = y0
        sig = out
    return sig.astype(np.int16), sat_cnt


def sim_fir_q15_sym(xn_i16: np.ndarray, L: int, half: list[int]) -> tuple[np.ndarray, int]:
    """Bit-exact Python equivalent of C symmetric-folded Q15 FIR (with +16384 rounding)."""
    M = (L - 1) // 2
    full = np.array(half + half[:-1][::-1], dtype=np.int64)
    padded = np.concatenate([np.zeros(L - 1, dtype=np.int64), xn_i16.astype(np.int64)])
    n = len(xn_i16)
    acc = full[M] * padded[M : M + n]
    for k in range(M):
        acc += full[k] * (padded[k : k + n] + padded[(L - 1 - k) : (L - 1 - k) + n])
    y32 = (acc + 16384) >> 15
    sat_cnt = int(np.sum((y32 > 32767) | (y32 < -32768)))
    y_i16 = np.clip(y32, -32768, 32767).astype(np.int16)
    return y_i16, sat_cnt


def sim_cmsis_fir_fast_q15(xn_i16: np.ndarray, L: int, half: list[int]) -> tuple[np.ndarray, int]:
    """Bit-exact Python equivalent of CMSIS-DSP arm_fir_fast_q15 (truncation >> 15 + SSAT16)."""
    full = np.array(half + half[:-1][::-1], dtype=np.int64)
    padded = np.concatenate([np.zeros(L - 1, dtype=np.int64), xn_i16.astype(np.int64)])
    n = len(xn_i16)
    acc = np.zeros(n, dtype=np.int64)
    for k in range(L):
        acc += full[L - 1 - k] * padded[k : k + n]
    y32 = acc >> 15
    sat_cnt = int(np.sum((y32 > 32767) | (y32 < -32768)))
    y_i16 = np.clip(y32, -32768, 32767).astype(np.int16)
    return y_i16, sat_cnt


def sim_decim3_q15_sym(xn_i16: np.ndarray, L_dec: int, dec_half: list[int], factor: int = 3) -> tuple[np.ndarray, int]:
    """Bit-exact Python equivalent of C 3x polyphase symmetric anti-aliasing decimator."""
    y_full, _ = sim_fir_q15_sym(xn_i16, L_dec, dec_half)
    y_dec = y_full[::factor]
    # Recompute exact sat_cnt only on emitted decimated samples
    M = (L_dec - 1) // 2
    full = np.array(dec_half + dec_half[:-1][::-1], dtype=np.int64)
    padded = np.concatenate([np.zeros(L_dec - 1, dtype=np.int64), xn_i16.astype(np.int64)])
    idxs = np.arange(0, len(xn_i16), factor)
    acc = full[M] * padded[idxs + M]
    for k in range(M):
        acc += full[k] * (padded[idxs + k] + padded[idxs + (L_dec - 1 - k)])
    y32 = (acc + 16384) >> 15
    sat_cnt = int(np.sum((y32 > 32767) | (y32 < -32768)))
    return y_dec, sat_cnt


def snr_db(ref: np.ndarray, sig: np.ndarray) -> float:
    err = sig - ref
    return 10.0 * math.log10(float(np.sum(ref * ref)) / max(float(np.sum(err * err)), 1e-30))


def tone_drop_db(xn_d: np.ndarray, y_d: np.ndarray, fs_in: int, f0: int, fs_out: int | None = None) -> float:
    if fs_out is None:
        fs_out = fs_in
    n_in = len(xn_d)
    k_in = int(round(f0 * n_in / fs_in))
    t_in = np.arange(n_in, dtype=np.float64)
    p_in = abs(np.dot(xn_d, np.exp(-2j * np.pi * k_in * t_in / n_in))) / n_in

    n_out = len(y_d)
    k_out = int(round(f0 * n_out / fs_out))
    t_out = np.arange(n_out, dtype=np.float64)
    p_out = abs(np.dot(y_d, np.exp(-2j * np.pi * k_out * t_out / n_out))) / n_out
    return 20.0 * math.log10(p_in / max(p_out, 1e-30))


def eval_aligned_snr(x_d: np.ndarray, y_d: np.ndarray, delay: int) -> float:
    n = min(len(x_d), len(y_d))
    if delay == 0:
        return snr_db(x_d[:n], y_d[:n])
    if delay > 0:
        return snr_db(x_d[: n - delay], y_d[delay:n])
    d = -delay
    return snr_db(x_d[d:n], y_d[: n - d])


def write_header(
    out_path: Path,
    shift_bs_q31: int,
    bs_q31: list[list[int]],
    shift_bs_q15: int,
    bs_q15: list[list[int]],
    sos_bs_f32: np.ndarray,
    shift_lp_q31: int,
    lp_q31: list[list[int]],
    L_lp: int,
    fir_lp_half: list[int],
    h_lp_f32: np.ndarray,
    L_bs: int,
    fir_bs_half: list[int],
    cmsis_fir_lp_q15: list[int],
    L_decim3: int,
    decim3_half: list[int],
    L_fir16k_lp: int,
    fir16k_lp_half: list[int],
    L_fir16k_bs: int,
    fir16k_bs_half: list[int],
) -> None:
    lines: list[str] = [
        "/* Auto-generated from host/filter_specs.json. DO NOT EDIT BY HAND. */",
        "#ifndef DSP_COEFFS_H",
        "#define DSP_COEFFS_H",
        "",
        "#include <stdint.h>",
        "",
        "#define DSP_FS_HZ            48000u",
        "#define DSP_FS_DECIM_HZ      16000u",
        "#define DSP_FRAME_SAMPLES    128u",
        "#define DSP_DECIM_FACTOR     3u",
        "#define DSP_DECIM_FRAME_IN   126u",
        "#define DSP_DECIM_FRAME_OUT  42u",
        "",
        f"#define IIR_BS_SECTIONS      {len(bs_q31)}u",
        f"#define IIR_BS_Q31_SHIFT     {shift_bs_q31}u",
        f"#define IIR_BS_Q15_SHIFT     {shift_bs_q15}u",
        f"#define IIR_LP_SECTIONS      {len(lp_q31)}u",
        f"#define IIR_LP_Q31_SHIFT     {shift_lp_q31}u",
        f"#define FIR_LP_LEN           {L_lp}u",
        f"#define FIR_LP_HALF_LEN      {(L_lp + 1) // 2}u",
        f"#define FIR_BS_LEN           {L_bs}u",
        f"#define FIR_BS_HALF_LEN      {(L_bs + 1) // 2}u",
        f"#define CMSIS_FIR_LP_TAPS    {len(cmsis_fir_lp_q15)}u",
        f"#define DECIM3_LEN           {L_decim3}u",
        f"#define DECIM3_HALF_LEN      {(L_decim3 + 1) // 2}u",
        f"#define FIR16K_LP_LEN        {L_fir16k_lp}u",
        f"#define FIR16K_LP_HALF_LEN   {(L_fir16k_lp + 1) // 2}u",
        f"#define FIR16K_BS_LEN        {L_fir16k_bs}u",
        f"#define FIR16K_BS_HALF_LEN   {(L_fir16k_bs + 1) // 2}u",
        "",
        "typedef struct { int32_t b0, b1, b2, na1, na2; } sos_q31_coeff_t;",
        "typedef struct { int16_t b0, b1, b2, na1, na2; } sos_q15_coeff_t;",
        "typedef struct { float   b0, b1, b2, na1, na2; } sos_f32_coeff_t;",
        "",
    ]

    def emit_sos(name: str, ctype: str, rows: list[list[int]]) -> None:
        lines.append(f"static const {ctype} {name}[{len(rows)}] = {{")
        for r in rows:
            lines.append(f"    {{ {r[0]}L, {r[1]}L, {r[2]}L, {r[3]}L, {r[4]}L }},")
        lines.append("};")
        lines.append("")

    emit_sos("k_iir_bs_q31", "sos_q31_coeff_t", bs_q31)

    lines.append(f"static const int32_t k_cmsis_iir_bs_q31[{len(bs_q31) * 5}] = {{")
    for r in bs_q31:
        lines.append(f"    {r[0]}L, {r[1]}L, {r[2]}L, {r[3]}L, {r[4]}L,")
    lines.append("};")
    lines.append("")

    lines.append(f"static const sos_q15_coeff_t k_iir_bs_q15[{len(bs_q15)}] = {{")
    for r in bs_q15:
        lines.append(f"    {{ {r[0]}, {r[1]}, {r[2]}, {r[3]}, {r[4]} }},")
    lines.append("};")
    lines.append("")

    lines.append(f"static const sos_f32_coeff_t k_iir_bs_f32[{len(sos_bs_f32)}] = {{")
    for r in sos_bs_f32:
        lines.append(f"    {{ {r[0]:.9e}f, {r[1]:.9e}f, {r[2]:.9e}f, {-r[4]:.9e}f, {-r[5]:.9e}f }},")
    lines.append("};")
    lines.append("")

    emit_sos("k_iir_lp_q31", "sos_q31_coeff_t", lp_q31)

    def emit_i16_arr(name: str, vals: list[int]) -> None:
        lines.append(f"static const int16_t {name}[{len(vals)}] = {{")
        for i in range(0, len(vals), 10):
            chunk = ", ".join(f"{v:6d}" for v in vals[i : i + 10])
            lines.append(f"    {chunk},")
        lines.append("};")
        lines.append("")

    emit_i16_arr("k_fir_lp_q15_half", fir_lp_half)
    emit_i16_arr("k_cmsis_fir_lp_q15", cmsis_fir_lp_q15)

    M_lp = (L_lp - 1) // 2
    lines.append(f"static const float k_fir_lp_f32_half[{M_lp + 1}] = {{")
    for i in range(0, M_lp + 1, 5):
        chunk = ", ".join(f"{float(v):.8e}f" for v in h_lp_f32[i : min(i + 5, M_lp + 1)])
        lines.append(f"    {chunk},")
    lines.append("};")
    lines.append("")

    emit_i16_arr("k_fir_bs_q15_half", fir_bs_half)
    emit_i16_arr("k_decim3_q15_half", decim3_half)
    emit_i16_arr("k_fir16k_lp_q15_half", fir16k_lp_half)
    emit_i16_arr("k_fir16k_bs_q15_half", fir16k_bs_half)
    lines.append("#endif /* DSP_COEFFS_H */")

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def read_wav_int16(path: Path) -> tuple[int, np.ndarray]:
    with wave.open(str(path), "rb") as wf:
        assert wf.getnchannels() == 1 and wf.getsampwidth() == 2
        fs = wf.getframerate()
        data = np.frombuffer(wf.readframes(wf.getnframes()), dtype="<i2").copy()
    return fs, data


def generate_header_from_meta(meta: dict, header_out: Path) -> dict:
    sos_lp = np.array(meta["sos_lp_bal"], dtype=np.float64)
    sos_bs = np.array(meta["sos_bs_bal"], dtype=np.float64)
    h_lp = np.array(meta["h_fir_lp"], dtype=np.float64)
    h_bs = np.array(meta["h_fir_bs"], dtype=np.float64)
    h_dec = np.array(meta["h_decim3"], dtype=np.float64)
    h_16k_lp = np.array(meta["h_fir16k_lp"], dtype=np.float64)
    h_16k_bs = np.array(meta["h_fir16k_bs"], dtype=np.float64)

    shift_bs_q31, bs_q31 = quantize_sos_q31(sos_bs)
    shift_bs_q15, bs_q15 = quantize_sos_q15(sos_bs)
    shift_lp_q31, lp_q31 = quantize_sos_q31(sos_lp)
    L_lp, fir_lp_half = quantize_fir_q15(h_lp)
    L_bs, fir_bs_half = quantize_fir_q15(h_bs)
    cmsis_fir_lp_q15 = make_cmsis_fir_q15_coeffs(L_lp, fir_lp_half)
    L_decim3, decim3_half = quantize_fir_q15(h_dec)
    L_16k_lp, fir16k_lp_half = quantize_fir_q15(h_16k_lp)
    L_16k_bs, fir16k_bs_half = quantize_fir_q15(h_16k_bs)

    write_header(
        header_out,
        shift_bs_q31, bs_q31,
        shift_bs_q15, bs_q15,
        sos_bs,
        shift_lp_q31, lp_q31,
        L_lp, fir_lp_half, h_lp,
        L_bs, fir_bs_half,
        cmsis_fir_lp_q15,
        L_decim3, decim3_half,
        L_16k_lp, fir16k_lp_half,
        L_16k_bs, fir16k_bs_half,
    )
    return {
        "sos_lp": sos_lp, "sos_bs": sos_bs, "h_lp": h_lp, "h_bs": h_bs,
        "h_dec": h_dec, "h_16k_lp": h_16k_lp, "h_16k_bs": h_16k_bs,
        "shift_bs_q31": shift_bs_q31, "bs_q31": bs_q31,
        "shift_bs_q15": shift_bs_q15, "bs_q15": bs_q15,
        "shift_lp_q31": shift_lp_q31, "lp_q31": lp_q31,
        "L_lp": L_lp, "fir_lp_half": fir_lp_half,
        "L_bs": L_bs, "fir_bs_half": fir_bs_half,
        "L_decim3": L_decim3, "decim3_half": decim3_half,
        "L_16k_lp": L_16k_lp, "fir16k_lp_half": fir16k_lp_half,
        "L_16k_bs": L_16k_bs, "fir16k_bs_half": fir16k_bs_half,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate dsp_coeffs.h and run bit-exact fixed-point simulation.")
    parser.add_argument("--spec", type=Path, default=SPEC_PATH, help="Path to filter_specs.json")
    parser.add_argument("--data-dir", type=Path, default=None, help="Directory for binary q15/f64/sim files")
    parser.add_argument("--from-wavs", action="store_true", help="Bootstrap data-dir directly from committed clean & noisy WAVs")
    parser.add_argument("--header-out", type=Path, default=FW_INC_DIR / "dsp_coeffs.h")
    args = parser.parse_args()

    meta = json.loads(args.spec.read_text(encoding="utf-8"))
    fs = int(meta["fs"])
    fs_dec = int(meta["fs_decim"])
    f0 = int(meta["f0"])
    D_fir_lp = int(meta["D_fir_lp"])
    D_fir_bs = int(meta["D_fir_bs"])
    D_iir_lp = int(meta["D_iir_lp"])
    D_dec16 = int(meta["D_decim3_16k"])
    D_16k_lp = D_dec16 + int(meta["D_fir16k_lp"])
    D_16k_bs = D_dec16 + int(meta["D_fir16k_bs"])

    q = generate_header_from_meta(meta, args.header_out)
    print(f"Generated {args.header_out}")

    if args.data_dir is None:
        return

    data_dir = args.data_dir
    data_dir.mkdir(parents=True, exist_ok=True)
    if args.from_wavs:
        wav_dir = REPO_DIR / "results" / "audio_samples"
        fs_c, x_i16 = read_wav_int16(wav_dir / "clean_ljspeech_48k.wav")
        fs_n, xn_i16 = read_wav_int16(wav_dir / "hw_mode0_bypass.wav")
        assert fs_c == fs and fs_n == fs and len(x_i16) == len(xn_i16)
        x_i16.astype("<i2").tofile(data_dir / "x_clean_q15.bin")
        xn_i16.astype("<i2").tofile(data_dir / "xn_noisy_q15.bin")
        xn_d0 = xn_i16.astype(np.float64) / 32768.0
        ref_iir_lp = filter_sos_f64(xn_d0, q["sos_lp"])
        ref_iir_bs = filter_sos_f64(xn_d0, q["sos_bs"])
        ref_fir_lp = filter_fir_f64(xn_d0, q["h_lp"])
        ref_fir_bs = filter_fir_f64(xn_d0, q["h_bs"])
        dec_f64 = filter_fir_f64(xn_d0, q["h_dec"])[::3]
        ref_dec_lp = filter_fir_f64(dec_f64, q["h_16k_lp"])
        ref_dec_bs = filter_fir_f64(dec_f64, q["h_16k_bs"])
        ref_iir_lp.astype("<f8").tofile(data_dir / "ref_iir_lp.f64")
        ref_iir_bs.astype("<f8").tofile(data_dir / "ref_iir_bs.f64")
        ref_fir_lp.astype("<f8").tofile(data_dir / "ref_fir_lp.f64")
        ref_fir_bs.astype("<f8").tofile(data_dir / "ref_fir_bs.f64")
        ref_dec_lp.astype("<f8").tofile(data_dir / "ref_dec3_fir16k_lp.f64")
        ref_dec_bs.astype("<f8").tofile(data_dir / "ref_dec3_fir16k_bs.f64")
    else:
        x_i16 = np.fromfile(data_dir / "x_clean_q15.bin", dtype="<i2")
        xn_i16 = np.fromfile(data_dir / "xn_noisy_q15.bin", dtype="<i2")
        ref_iir_lp = np.fromfile(data_dir / "ref_iir_lp.f64", dtype="<f8")
        ref_iir_bs = np.fromfile(data_dir / "ref_iir_bs.f64", dtype="<f8")
        ref_fir_lp = np.fromfile(data_dir / "ref_fir_lp.f64", dtype="<f8")
        ref_fir_bs = np.fromfile(data_dir / "ref_fir_bs.f64", dtype="<f8")
        dec_f64 = filter_fir_f64(xn_i16.astype(np.float64) / 32768.0, q["h_dec"])[::3]
        ref_dec_lp = filter_fir_f64(dec_f64, q["h_16k_lp"])
        ref_dec_bs = filter_fir_f64(dec_f64, q["h_16k_bs"])
        ref_dec_lp.astype("<f8").tofile(data_dir / "ref_dec3_fir16k_lp.f64")
        ref_dec_bs.astype("<f8").tofile(data_dir / "ref_dec3_fir16k_bs.f64")

    x_d = x_i16.astype(np.float64) / 32768.0
    xn_d = xn_i16.astype(np.float64) / 32768.0
    x_16k_ref = filter_fir_f64(x_d, q["h_dec"])[::3]
    print(f"Running bit-exact v2.0 offline simulation on N={len(xn_i16)} samples (SNR_in={snr_db(x_d, xn_d):.2f} dB)...")

    y_bs_q31, sat_bs_q31 = sim_sos_q31(xn_i16, q["shift_bs_q31"], q["bs_q31"])
    y_bs_q15, sat_bs_q15 = sim_sos_q15(xn_i16, q["shift_bs_q15"], q["bs_q15"])
    y_lp_q31, sat_lp_q31 = sim_sos_q31(xn_i16, q["shift_lp_q31"], q["lp_q31"])
    y_fir_lp_q15, sat_fir_lp = sim_fir_q15_sym(xn_i16, q["L_lp"], q["fir_lp_half"])
    y_fir_bs_q15, sat_fir_bs = sim_fir_q15_sym(xn_i16, q["L_bs"], q["fir_bs_half"])
    y_cmsis_iir, sat_cmsis_iir = sim_cmsis_sos_q31(xn_i16, q["shift_bs_q31"], q["bs_q31"])
    y_cmsis_fir, sat_cmsis_fir = sim_cmsis_fir_fast_q15(xn_i16, q["L_lp"], q["fir_lp_half"])

    y_dec_q15, sat_dec = sim_decim3_q15_sym(xn_i16, q["L_decim3"], q["decim3_half"])
    y_dec_lp, sat_dec_lp = sim_fir_q15_sym(y_dec_q15, q["L_16k_lp"], q["fir16k_lp_half"])
    y_dec_bs, sat_dec_bs = sim_fir_q15_sym(y_dec_q15, q["L_16k_bs"], q["fir16k_bs_half"])

    y_bs_q31.astype("<i2").tofile(data_dir / "sim_mode2_iir_bs_q31.bin")
    y_bs_q15.astype("<i2").tofile(data_dir / "sim_mode3_iir_bs_q15.bin")
    y_lp_q31.astype("<i2").tofile(data_dir / "sim_mode4_iir_lp_q31.bin")
    y_fir_lp_q15.astype("<i2").tofile(data_dir / "sim_mode5_fir_lp_q15.bin")
    y_fir_bs_q15.astype("<i2").tofile(data_dir / "sim_mode7_fir_bs_q15.bin")
    y_cmsis_iir.astype("<i2").tofile(data_dir / "sim_mode8_cmsis_iir_q31.bin")
    y_cmsis_fir.astype("<i2").tofile(data_dir / "sim_mode9_cmsis_fir_q15.bin")
    y_dec_lp.astype("<i2").tofile(data_dir / "sim_mode10_dec3_firlp241.bin")
    y_dec_bs.astype("<i2").tofile(data_dir / "sim_mode11_dec3_firbs177.bin")

    diff_iir_cmsis = int(np.max(np.abs(y_cmsis_iir.astype(np.int32) - y_bs_q31.astype(np.int32))))
    diff_fir_cmsis = int(np.max(np.abs(y_cmsis_fir.astype(np.int32) - y_fir_lp_q15.astype(np.int32))))
    print(f"Parity check: CMSIS IIR vs Hand-tuned max diff = {diff_iir_cmsis} LSB | CMSIS FIR vs Hand-tuned max diff = {diff_fir_cmsis} LSB")

    cases = [
        ("Mode 2:  BS IIR Q31 (hand)", y_bs_q31.astype(np.float64) / 32768.0, fs, x_d, 0, sat_bs_q31, ref_iir_bs),
        ("Mode 8:  CMSIS IIR BS Q31",  y_cmsis_iir.astype(np.float64) / 32768.0, fs, x_d, 0, sat_cmsis_iir, ref_iir_bs),
        ("Mode 5:  LP FIR Q15 (241t)", y_fir_lp_q15.astype(np.float64) / 32768.0, fs, x_d, D_fir_lp, sat_fir_lp, ref_fir_lp),
        ("Mode 9:  CMSIS FIR LP Q15",  y_cmsis_fir.astype(np.float64) / 32768.0, fs, x_d, D_fir_lp, sat_cmsis_fir, ref_fir_lp),
        ("Mode 10: Dec3+16k LP 241t",  y_dec_lp.astype(np.float64) / 32768.0, fs_dec, x_16k_ref, int(meta["D_fir16k_lp"]), sat_dec + sat_dec_lp, ref_dec_lp),
        ("Mode 11: Dec3+16k BS 177t",  y_dec_bs.astype(np.float64) / 32768.0, fs_dec, x_16k_ref, int(meta["D_fir16k_bs"]), sat_dec + sat_dec_bs, ref_dec_bs),
    ]
    print(f"\n{'Filter Mode':<28} | {'Drop@3260Hz':>11} | {'SNR_al(dB)':>10} | {'SQNR(dB)':>10} | {'SatCnt':>7}")
    print("-" * 80)
    for name, sig, fs_out, xref, delay, sat, ref in cases:
        drop = tone_drop_db(xn_d, sig, fs, f0, fs_out=fs_out)
        s_al = eval_aligned_snr(xref, sig, delay)
        vs_ref = snr_db(ref[: len(sig)], sig)
        print(f"{name:<28} | {drop:8.2f} dB | {s_al:8.2f} dB | {vs_ref:8.2f} dB | {sat:7d}")


if __name__ == "__main__":
    main()
