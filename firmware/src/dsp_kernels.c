#include "dsp_kernels.h"
#include "dsp_coeffs.h"
#include <string.h>

/* DF-I biquad states */
typedef struct { int32_t x1, x2, y1, y2; } sos_q31_state_t;
typedef struct { int16_t x1, x2, y1, y2; } sos_q15_state_t;
typedef struct { float   x1, x2, y1, y2; } sos_f32_state_t;

static sos_q31_state_t s_iir_bs_q31_st[IIR_BS_SECTIONS];
static sos_q15_state_t s_iir_bs_q15_st[IIR_BS_SECTIONS];
static sos_f32_state_t s_iir_bs_f32_st[IIR_BS_SECTIONS];
static sos_q31_state_t s_iir_lp_q31_st[IIR_LP_SECTIONS];

/* Shared scratch buffer for cascaded Q31/float32 SOS frames (512 bytes) */
static union {
    int32_t q31[DSP_FRAME_SAMPLES];
    float   f32[DSP_FRAME_SAMPLES];
    int16_t q15[DSP_FRAME_SAMPLES];
} s_scratch;

/* Linear delay + frame buffers for symmetric FIR (zero modulo branching in hot loop) */
static int16_t s_fir_lp_q15_buf[(FIR_LP_LEN - 1u) + DSP_FRAME_SAMPLES];
static float   s_fir_lp_f32_buf[(FIR_LP_LEN - 1u) + DSP_FRAME_SAMPLES];
static int16_t s_fir_bs_q15_buf[(FIR_BS_LEN - 1u) + DSP_FRAME_SAMPLES];

void dsp_kernels_reset(void)
{
    memset(s_iir_bs_q31_st, 0, sizeof(s_iir_bs_q31_st));
    memset(s_iir_bs_q15_st, 0, sizeof(s_iir_bs_q15_st));
    memset(s_iir_bs_f32_st, 0, sizeof(s_iir_bs_f32_st));
    memset(s_iir_lp_q31_st, 0, sizeof(s_iir_lp_q31_st));
    memset(s_fir_lp_q15_buf, 0, sizeof(s_fir_lp_q15_buf));
    memset(s_fir_lp_f32_buf, 0, sizeof(s_fir_lp_f32_buf));
    memset(s_fir_bs_q15_buf, 0, sizeof(s_fir_bs_q15_buf));
}

static inline void inc_sat_cnt(uint16_t *sat_cnt)
{
    if (*sat_cnt < 0xFFFFu) {
        (*sat_cnt)++;
    }
}

static inline int32_t sat_q31(int64_t v, uint16_t *sat_cnt)
{
    if (v > 2147483647LL) {
        inc_sat_cnt(sat_cnt);
        return 2147483647L;
    }
    if (v < -2147483648LL) {
        inc_sat_cnt(sat_cnt);
        return (-2147483647L - 1L);
    }
    return (int32_t)v;
}

static inline int16_t sat_q15(int32_t v, uint16_t *sat_cnt)
{
    if (v > 32767L) {
        inc_sat_cnt(sat_cnt);
        return 32767;
    }
    if (v < -32768L) {
        inc_sat_cnt(sat_cnt);
        return -32768;
    }
    return (int16_t)v;
}

static uint16_t run_sos_q31(
    const sos_q31_coeff_t *coeffs,
    sos_q31_state_t *states,
    uint32_t n_sec,
    uint32_t shift,
    const int16_t *in,
    int16_t *out,
    uint16_t n)
{
    uint16_t sat_cnt = 0u;
    const uint32_t rshift = 31u - shift;
    const int64_t rnd = (int64_t)1LL << (rshift - 1u);

    for (uint16_t i = 0u; i < n; ++i) {
        s_scratch.q31[i] = ((int32_t)in[i]) << 16;
    }

    for (uint32_t s = 0u; s < n_sec; ++s) {
        const int32_t b0  = coeffs[s].b0;
        const int32_t b1  = coeffs[s].b1;
        const int32_t b2  = coeffs[s].b2;
        const int32_t na1 = coeffs[s].na1;
        const int32_t na2 = coeffs[s].na2;
        int32_t x1 = states[s].x1;
        int32_t x2 = states[s].x2;
        int32_t y1 = states[s].y1;
        int32_t y2 = states[s].y2;

        for (uint16_t i = 0u; i < n; ++i) {
            int32_t x0 = s_scratch.q31[i];
            int64_t acc = (int64_t)b0 * x0
                        + (int64_t)b1 * x1
                        + (int64_t)b2 * x2
                        + (int64_t)na1 * y1
                        + (int64_t)na2 * y2;
            int32_t y0 = sat_q31((acc + rnd) >> rshift, &sat_cnt);
            x2 = x1;
            x1 = x0;
            y2 = y1;
            y1 = y0;
            s_scratch.q31[i] = y0;
        }
        states[s].x1 = x1;
        states[s].x2 = x2;
        states[s].y1 = y1;
        states[s].y2 = y2;
    }

    for (uint16_t i = 0u; i < n; ++i) {
        int32_t v = (int32_t)(((int64_t)s_scratch.q31[i] + 32768LL) >> 16);
        out[i] = sat_q15(v, &sat_cnt);
    }
    return sat_cnt;
}

static uint16_t run_sos_q15(
    const sos_q15_coeff_t *coeffs,
    sos_q15_state_t *states,
    uint32_t n_sec,
    uint32_t shift,
    const int16_t *in,
    int16_t *out,
    uint16_t n)
{
    uint16_t sat_cnt = 0u;
    const uint32_t rshift = 15u - shift;
    const int32_t rnd = (int32_t)1L << (rshift - 1u);

    for (uint16_t i = 0u; i < n; ++i) {
        s_scratch.q15[i] = in[i];
    }

    for (uint32_t s = 0u; s < n_sec; ++s) {
        const int32_t b0  = coeffs[s].b0;
        const int32_t b1  = coeffs[s].b1;
        const int32_t b2  = coeffs[s].b2;
        const int32_t na1 = coeffs[s].na1;
        const int32_t na2 = coeffs[s].na2;
        int32_t x1 = states[s].x1;
        int32_t x2 = states[s].x2;
        int32_t y1 = states[s].y1;
        int32_t y2 = states[s].y2;

        for (uint16_t i = 0u; i < n; ++i) {
            int32_t x0 = s_scratch.q15[i];
            int32_t acc = b0 * x0 + b1 * x1 + b2 * x2 + na1 * y1 + na2 * y2;
            int16_t y0 = sat_q15((acc + rnd) >> rshift, &sat_cnt);
            x2 = x1;
            x1 = x0;
            y2 = y1;
            y1 = y0;
            s_scratch.q15[i] = y0;
        }
        states[s].x1 = (int16_t)x1;
        states[s].x2 = (int16_t)x2;
        states[s].y1 = (int16_t)y1;
        states[s].y2 = (int16_t)y2;
    }

    memcpy(out, s_scratch.q15, (size_t)n * sizeof(int16_t));
    return sat_cnt;
}

static uint16_t run_sos_f32(
    const sos_f32_coeff_t *coeffs,
    sos_f32_state_t *states,
    uint32_t n_sec,
    const int16_t *in,
    int16_t *out,
    uint16_t n)
{
    uint16_t sat_cnt = 0u;
    const float inv_q15 = 1.0f / 32768.0f;

    for (uint16_t i = 0u; i < n; ++i) {
        s_scratch.f32[i] = (float)in[i] * inv_q15;
    }

    for (uint32_t s = 0u; s < n_sec; ++s) {
        const float b0  = coeffs[s].b0;
        const float b1  = coeffs[s].b1;
        const float b2  = coeffs[s].b2;
        const float na1 = coeffs[s].na1;
        const float na2 = coeffs[s].na2;
        float x1 = states[s].x1;
        float x2 = states[s].x2;
        float y1 = states[s].y1;
        float y2 = states[s].y2;

        for (uint16_t i = 0u; i < n; ++i) {
            float x0 = s_scratch.f32[i];
            float y0 = b0 * x0 + b1 * x1 + b2 * x2 + na1 * y1 + na2 * y2;
            x2 = x1;
            x1 = x0;
            y2 = y1;
            y1 = y0;
            s_scratch.f32[i] = y0;
        }
        states[s].x1 = x1;
        states[s].x2 = x2;
        states[s].y1 = y1;
        states[s].y2 = y2;
    }

    for (uint16_t i = 0u; i < n; ++i) {
        float scaled = s_scratch.f32[i] * 32768.0f;
        int32_t v = (scaled >= 0.0f) ? (int32_t)(scaled + 0.5f) : (int32_t)(scaled - 0.5f);
        out[i] = sat_q15(v, &sat_cnt);
    }
    return sat_cnt;
}

static uint16_t run_fir_q15_sym(
    const int16_t *h_half,
    int16_t *buf,
    uint32_t L,
    const int16_t *in,
    int16_t *out,
    uint16_t n)
{
    uint16_t sat_cnt = 0u;
    const uint32_t hist = L - 1u;
    const uint32_t M = hist >> 1;
    const int32_t h_mid = (int32_t)h_half[M];

    memcpy(&buf[hist], in, (size_t)n * sizeof(int16_t));

    for (uint16_t i = 0u; i < n; ++i) {
        const int16_t *p_lo = &buf[i];
        const int16_t *p_hi = &buf[i + hist];
        const int16_t *ph   = h_half;
        int32_t acc = h_mid * (int32_t)p_lo[M];

        uint32_t k = M;
        while (k >= 4u) {
            acc += (int32_t)ph[0] * ((int32_t)p_lo[0] + (int32_t)p_hi[0]);
            acc += (int32_t)ph[1] * ((int32_t)p_lo[1] + (int32_t)p_hi[-1]);
            acc += (int32_t)ph[2] * ((int32_t)p_lo[2] + (int32_t)p_hi[-2]);
            acc += (int32_t)ph[3] * ((int32_t)p_lo[3] + (int32_t)p_hi[-3]);
            ph   += 4;
            p_lo += 4;
            p_hi -= 4;
            k    -= 4u;
        }
        while (k > 0u) {
            acc += (int32_t)(*ph++) * ((int32_t)(*p_lo++) + (int32_t)(*p_hi--));
            k--;
        }
        out[i] = sat_q15((acc + 16384L) >> 15, &sat_cnt);
    }

    memmove(buf, &buf[n], (size_t)hist * sizeof(int16_t));
    return sat_cnt;
}

static uint16_t run_fir_f32_sym(
    const float *h_half,
    float *buf,
    uint32_t L,
    const int16_t *in,
    int16_t *out,
    uint16_t n)
{
    uint16_t sat_cnt = 0u;
    const uint32_t hist = L - 1u;
    const uint32_t M = hist >> 1;
    const float inv_q15 = 1.0f / 32768.0f;

    for (uint16_t i = 0u; i < n; ++i) {
        buf[hist + i] = (float)in[i] * inv_q15;
    }

    for (uint16_t i = 0u; i < n; ++i) {
        const float *p_lo = &buf[i];
        const float *p_hi = &buf[i + hist];
        float acc = h_half[M] * p_lo[M];
        for (uint32_t k = 0u; k < M; ++k) {
            acc += h_half[k] * (p_lo[k] + p_hi[-(int32_t)k]);
        }
        float scaled = acc * 32768.0f;
        int32_t v = (scaled >= 0.0f) ? (int32_t)(scaled + 0.5f) : (int32_t)(scaled - 0.5f);
        out[i] = sat_q15(v, &sat_cnt);
    }

    memmove(buf, &buf[n], (size_t)hist * sizeof(float));
    return sat_cnt;
}

uint16_t dsp_kernels_process(uint8_t mode, const int16_t *in, int16_t *out, uint16_t n)
{
    if (in == NULL || out == NULL || n == 0u) {
        return 0u;
    }
    if (n > DSP_FRAME_SAMPLES) {
        n = DSP_FRAME_SAMPLES;
    }

    switch (mode) {
    case DSP_MODE_BYPASS:
        memcpy(out, in, (size_t)n * sizeof(int16_t));
        return 0u;
    case DSP_MODE_IIR_BS_F32:
        return run_sos_f32(k_iir_bs_f32, s_iir_bs_f32_st, IIR_BS_SECTIONS, in, out, n);
    case DSP_MODE_IIR_BS_Q31:
        return run_sos_q31(k_iir_bs_q31, s_iir_bs_q31_st, IIR_BS_SECTIONS, IIR_BS_Q31_SHIFT, in, out, n);
    case DSP_MODE_IIR_BS_Q15:
        return run_sos_q15(k_iir_bs_q15, s_iir_bs_q15_st, IIR_BS_SECTIONS, IIR_BS_Q15_SHIFT, in, out, n);
    case DSP_MODE_IIR_LP_Q31:
        return run_sos_q31(k_iir_lp_q31, s_iir_lp_q31_st, IIR_LP_SECTIONS, IIR_LP_Q31_SHIFT, in, out, n);
    case DSP_MODE_FIR_LP_Q15:
        return run_fir_q15_sym(k_fir_lp_q15_half, s_fir_lp_q15_buf, FIR_LP_LEN, in, out, n);
    case DSP_MODE_FIR_LP_F32:
        return run_fir_f32_sym(k_fir_lp_f32_half, s_fir_lp_f32_buf, FIR_LP_LEN, in, out, n);
    case DSP_MODE_FIR_BS_Q15:
        return run_fir_q15_sym(k_fir_bs_q15_half, s_fir_bs_q15_buf, FIR_BS_LEN, in, out, n);
    default:
        memcpy(out, in, (size_t)n * sizeof(int16_t));
        return 0u;
    }
}

const char *dsp_mode_short_name(uint8_t mode)
{
    static const char *const k_names[DSP_MODE_COUNT] = {
        "BYPASS",
        "IIR_BS_F32",
        "IIR_BS_Q31",
        "IIR_BS_Q15",
        "IIR_LP_Q31",
        "FIR_LP_Q15",
        "FIR_LP_F32",
        "FIR_BS_Q15"
    };
    return (mode < DSP_MODE_COUNT) ? k_names[mode] : "UNKNOWN";
}
