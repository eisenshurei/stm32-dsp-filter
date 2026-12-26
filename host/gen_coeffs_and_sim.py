"""Generate fixed-point C header (dsp_coeffs.h) from filter_specs.json and run bit-exact offline simulation."""

from __future__ import annotations

import argparse
import json
import math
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


def sim_sos_q31(xn_i16: np.ndarray, shift: int, coeffs: list[list[int]]) -> tuple[np.ndarray, int]:
    """Bit-exact Python equivalent of C biquad DF-I Q31 cascade."""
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
    """Bit-exact Python equivalent of C symmetric-folded Q15 FIR."""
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
    if delay > 0:
        return snr_db(x_d[: n - delay], y_d[delay:])
    d = -delay
    return snr_db(x_d[d:], y_d[: n - d])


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
) -> None:
    lines: list[str] = [
        "/* Auto-generated from host/filter_specs.json. DO NOT EDIT BY HAND. */",
        "#ifndef DSP_COEFFS_H",
        "#define DSP_COEFFS_H",
        "",
        "#include <stdint.h>",
        "",
        "#define DSP_FS_HZ            48000u",
        "#define DSP_FRAME_SAMPLES    128u",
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

    M_lp = (L_lp - 1) // 2
    lines.append(f"static const float k_fir_lp_f32_half[{M_lp + 1}] = {{")
    for i in range(0, M_lp + 1, 5):
        chunk = ", ".join(f"{float(v):.8e}f" for v in h_lp_f32[i : min(i + 5, M_lp + 1)])
        lines.append(f"    {chunk},")
    lines.append("};")
    lines.append("")

    emit_i16_arr("k_fir_bs_q15_half", fir_bs_half)
    lines.append("#endif /* DSP_COEFFS_H */")

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate dsp_coeffs.h and run bit-exact fixed-point simulation.")
    parser.add_argument("--spec", type=Path, default=SPEC_PATH, help="Path to filter_specs.json")
    parser.add_argument("--data-dir", type=Path, default=None, help="Directory with x_clean_q15.bin, xn_noisy_q15.bin, and ref_*.f64")
    parser.add_argument("--header-out", type=Path, default=FW_INC_DIR / "dsp_coeffs.h")
    args = parser.parse_args()

    meta = json.loads(args.spec.read_text(encoding="utf-8"))
    fs = int(meta["fs"])
    f0 = int(meta["f0"])
    D_fir_lp = int(meta["D_fir_lp"])
    D_fir_bs = int(meta["D_fir_bs"])
    D_iir_lp = int(meta["D_iir_lp"])

    sos_lp = np.array(meta["sos_lp_bal"], dtype=np.float64)
    sos_bs = np.array(meta["sos_bs_bal"], dtype=np.float64)
    h_lp = np.array(meta["h_fir_lp"], dtype=np.float64)
    h_bs = np.array(meta["h_fir_bs"], dtype=np.float64)

    shift_bs_q31, bs_q31 = quantize_sos_q31(sos_bs)
    shift_bs_q15, bs_q15 = quantize_sos_q15(sos_bs)
    shift_lp_q31, lp_q31 = quantize_sos_q31(sos_lp)
    L_lp, fir_lp_half = quantize_fir_q15(h_lp)
    L_bs, fir_bs_half = quantize_fir_q15(h_bs)

    write_header(
        args.header_out,
        shift_bs_q31, bs_q31,
        shift_bs_q15, bs_q15,
        sos_bs,
        shift_lp_q31, lp_q31,
        L_lp, fir_lp_half, h_lp,
        L_bs, fir_bs_half,
    )
    print(f"Generated {args.header_out}")

    if args.data_dir is None:
        return

    data_dir = args.data_dir
    x_i16 = np.fromfile(data_dir / "x_clean_q15.bin", dtype="<i2")
    xn_i16 = np.fromfile(data_dir / "xn_noisy_q15.bin", dtype="<i2")
    ref_iir_lp = np.fromfile(data_dir / "ref_iir_lp.f64", dtype="<f8")
    ref_iir_bs = np.fromfile(data_dir / "ref_iir_bs.f64", dtype="<f8")
    ref_fir_lp = np.fromfile(data_dir / "ref_fir_lp.f64", dtype="<f8")
    ref_fir_bs = np.fromfile(data_dir / "ref_fir_bs.f64", dtype="<f8")

    x_d = x_i16.astype(np.float64) / 32768.0
    xn_d = xn_i16.astype(np.float64) / 32768.0
    print(f"Running bit-exact offline simulation on N={len(xn_i16)} samples (SNR_in={snr_db(x_d, xn_d):.2f} dB)...")

    y_bs_q31, sat_bs_q31 = sim_sos_q31(xn_i16, shift_bs_q31, bs_q31)
    y_bs_q15, sat_bs_q15 = sim_sos_q15(xn_i16, shift_bs_q15, bs_q15)
    y_lp_q31, sat_lp_q31 = sim_sos_q31(xn_i16, shift_lp_q31, lp_q31)
    y_fir_lp_q15, sat_fir_lp = sim_fir_q15_sym(xn_i16, L_lp, fir_lp_half)
    y_fir_bs_q15, sat_fir_bs = sim_fir_q15_sym(xn_i16, L_bs, fir_bs_half)

    y_bs_q31.astype("<i2").tofile(data_dir / "sim_mode2_iir_bs_q31.bin")
    y_bs_q15.astype("<i2").tofile(data_dir / "sim_mode3_iir_bs_q15.bin")
    y_lp_q31.astype("<i2").tofile(data_dir / "sim_mode4_iir_lp_q31.bin")
    y_fir_lp_q15.astype("<i2").tofile(data_dir / "sim_mode5_fir_lp_q15.bin")
    y_fir_bs_q15.astype("<i2").tofile(data_dir / "sim_mode7_fir_bs_q15.bin")

    cases = [
        ("MATLAB f64 BS IIR (ref)", ref_iir_bs, 0, 0, None),
        ("Mode 2: BS IIR Q31", y_bs_q31.astype(np.float64) / 32768.0, 0, sat_bs_q31, ref_iir_bs),
        ("Mode 3: BS IIR Q15 (ctrl)", y_bs_q15.astype(np.float64) / 32768.0, 0, sat_bs_q15, ref_iir_bs),
        ("MATLAB f64 LP IIR (ref)", ref_iir_lp, D_iir_lp, 0, None),
        ("Mode 4: LP IIR Q31 (23-ord)", y_lp_q31.astype(np.float64) / 32768.0, D_iir_lp, sat_lp_q31, ref_iir_lp),
        ("MATLAB f64 LP FIR (ref)", ref_fir_lp, D_fir_lp, 0, None),
        ("Mode 5: LP FIR Q15 (241t)", y_fir_lp_q15.astype(np.float64) / 32768.0, D_fir_lp, sat_fir_lp, ref_fir_lp),
        ("MATLAB f64 BS FIR (ref)", ref_fir_bs, D_fir_bs, 0, None),
        ("Mode 7: BS FIR Q15 (529t)", y_fir_bs_q15.astype(np.float64) / 32768.0, D_fir_bs, sat_fir_bs, ref_fir_bs),
    ]
    print(f"\n{'Filter Mode':<28} | {'Drop@3260Hz':>11} | {'SNR_al(dB)':>10} | {'vsRef(dB)':>10} | {'SatCnt':>7}")
    print("-" * 80)
    for name, sig, delay, sat, ref in cases:
        drop = tone_drop_db(xn_d, sig, fs, f0)
        s_al = eval_aligned_snr(x_d, sig, delay)
        vs_ref = snr_db(ref, sig) if ref is not None else float("inf")
        vs_str = f"{vs_ref:8.2f} dB" if math.isfinite(vs_ref) else "      REF"
        print(f"{name:<28} | {drop:8.2f} dB | {s_al:8.2f} dB | {vs_str:>10} | {sat:7d}")


if __name__ == "__main__":
    main()
