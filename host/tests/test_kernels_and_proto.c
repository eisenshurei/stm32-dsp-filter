/*
 * Native C11 boundary, fault-injection, and DSP verification suite.
 * Compiles the exact same firmware/src/dsp_kernels.c and firmware/src/dsp_protocol.c
 * on the host under -Wall -Wextra -Werror -fsanitize=address,undefined.
 */

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dsp_coeffs.h"
#include "dsp_kernels.h"
#include "dsp_protocol.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int g_pass = 0;

static void check(int cond, const char *msg)
{
    if (!cond) {
        fprintf(stderr, "[FAIL] %s\n", msg);
        exit(1);
    }
    g_pass++;
}

static size_t build_host_frame(uint8_t *dst, uint8_t cmd, const uint8_t *pay, uint16_t len)
{
    dst[0] = DSP_SOF_HOST_0;
    dst[1] = DSP_SOF_HOST_1;
    dst[2] = cmd;
    dst[3] = (uint8_t)(len & 0xFFu);
    dst[4] = (uint8_t)((len >> 8) & 0xFFu);
    if (len > 0u && pay != NULL) {
        memcpy(&dst[5], pay, len);
    }
    uint16_t crc = dsp_crc16_buf(&dst[2], (uint32_t)(3u + len));
    dst[5u + len] = (uint8_t)(crc & 0xFFu);
    dst[6u + len] = (uint8_t)((crc >> 8) & 0xFFu);
    return (size_t)(7u + len);
}

static void test_crc16_standard_vector(void)
{
    const uint8_t vec[] = "123456789";
    uint16_t crc = dsp_crc16_buf(vec, 9u);
    check(crc == 0x29B1u, "CRC-16/CCITT-FALSE standard vector '123456789' == 0x29B1");
}

static void test_protocol_fault_injection(void)
{
    dsp_parser_t parser;
    dsp_req_t req;
    uint8_t frame[300];
    uint8_t rsp[300];

    dsp_parser_init(&parser);

    /* 1. Valid frame prefixed by garbage and repeated 0x55 bytes */
    uint8_t mode_pay[1] = { DSP_MODE_IIR_BS_Q31 };
    size_t flen = build_host_frame(frame, DSP_CMD_SET_MODE, mode_pay, 1u);
    const uint8_t noise[] = { 0x00, 0xFF, 0x55, 0x55, 0x12, 0x55 };
    int got = 0;
    for (size_t i = 0; i < sizeof(noise); ++i) {
        got += dsp_parser_feed(&parser, noise[i], &req);
    }
    check(got == 0, "Garbage bytes + repeated SOF0 do not trigger false frame");
    for (size_t i = 0; i < flen; ++i) {
        got += dsp_parser_feed(&parser, frame[i], &req);
    }
    check(got == 1 && req.cmd == DSP_CMD_SET_MODE && req.len == 1u && req.payload[0] == DSP_MODE_IIR_BS_Q31,
          "Parser synchronizes and decodes valid SET_MODE frame");

    /* 2. Corrupted CRC must be rejected, and subsequent valid frame must recover immediately */
    frame[flen - 1u] ^= 0x01u;
    got = 0;
    for (size_t i = 0; i < flen; ++i) {
        got += dsp_parser_feed(&parser, frame[i], &req);
    }
    check(got == 0, "1-bit flipped CRC frame is strictly rejected");

    size_t info_len = build_host_frame(frame, DSP_CMD_GET_INFO, NULL, 0u);
    for (size_t i = 0; i < info_len; ++i) {
        got += dsp_parser_feed(&parser, frame[i], &req);
    }
    check(got == 1 && req.cmd == DSP_CMD_GET_INFO && req.len == 0u,
          "Parser recovers cleanly on next valid frame after CRC error");

    /* 3. Oversized length (> DSP_PROTO_MAX_PAY) must reset parser safely */
    const uint8_t oversized[] = { DSP_SOF_HOST_0, DSP_SOF_HOST_1, DSP_CMD_PROC_FRAME, 0xFF, 0x03 };
    got = 0;
    for (size_t i = 0; i < sizeof(oversized); ++i) {
        got += dsp_parser_feed(&parser, oversized[i], &req);
    }
    check(got == 0, "Oversized length header rejected safely without buffer overflow");
    for (size_t i = 0; i < info_len; ++i) {
        got += dsp_parser_feed(&parser, frame[i], &req);
    }
    check(got == 1 && req.cmd == DSP_CMD_GET_INFO,
          "Parser recovers cleanly after oversized length attack");

    /* 4. Response builder boundary checks */
    check(dsp_build_rsp(NULL, DSP_RSP_INFO, NULL, 0u) == 0u, "dsp_build_rsp rejects NULL dst");
    check(dsp_build_rsp(rsp, DSP_RSP_INFO, mode_pay, DSP_PROTO_MAX_PAY + 1u) == 0u,
          "dsp_build_rsp rejects oversized payload");
    check(dsp_build_rsp(rsp, DSP_RSP_INFO, NULL, 4u) == 0u,
          "dsp_build_rsp rejects NULL payload when pay_len > 0");
    uint16_t rlen = dsp_build_rsp(rsp, DSP_RSP_MODE_ACK, mode_pay, 1u);
    check(rlen == 8u && rsp[0] == DSP_SOF_MCU_0 && rsp[1] == DSP_SOF_MCU_1,
          "dsp_build_rsp builds valid framed response");
}

static void test_kernel_defensive_boundaries(void)
{
    int16_t in[DSP_FRAME_SAMPLES];
    int16_t out[DSP_FRAME_SAMPLES];
    memset(in, 0, sizeof(in));
    memset(out, 0x5A, sizeof(out));

    check(dsp_kernels_process(DSP_MODE_IIR_BS_Q31, NULL, out, DSP_FRAME_SAMPLES) == 0u,
          "NULL input pointer handled safely");
    check(dsp_kernels_process(DSP_MODE_IIR_BS_Q31, in, NULL, DSP_FRAME_SAMPLES) == 0u,
          "NULL output pointer handled safely");
    check(dsp_kernels_process(DSP_MODE_IIR_BS_Q31, in, out, 0u) == 0u,
          "Zero sample count handled safely");

    /* Oversized n must clamp to DSP_FRAME_SAMPLES without ASan overflow */
    for (uint16_t i = 0; i < DSP_FRAME_SAMPLES; ++i) {
        in[i] = (int16_t)(i * 100 - 6400);
    }
    dsp_kernels_reset();
    (void)dsp_kernels_process(DSP_MODE_BYPASS, in, out, (uint16_t)(DSP_FRAME_SAMPLES + 64u));
    check(memcmp(in, out, sizeof(in)) == 0, "Oversized frame length clamps safely to DSP_FRAME_SAMPLES");

    /* Invalid mode falls back safely to bypass */
    memset(out, 0, sizeof(out));
    (void)dsp_kernels_process(0xFEu, in, out, DSP_FRAME_SAMPLES);
    check(memcmp(in, out, sizeof(in)) == 0, "Invalid mode ID safely falls back to bypass");
    check(strcmp(dsp_mode_short_name(0xFEu), "UNKNOWN") == 0, "Invalid mode name returns UNKNOWN");
}

static void test_state_reset_and_dc_gain(void)
{
    int16_t dc[DSP_FRAME_SAMPLES];
    int16_t zeros[DSP_FRAME_SAMPLES];
    int16_t out[DSP_FRAME_SAMPLES];

    for (uint16_t i = 0; i < DSP_FRAME_SAMPLES; ++i) {
        dc[i] = 16384;
        zeros[i] = 0;
    }

    for (uint8_t m = 0; m < DSP_MODE_COUNT; ++m) {
        dsp_kernels_reset();
        /* Feed 40 frames (5120 samples) of DC = +16384 to reach steady state */
        uint32_t total_sat = 0u;
        for (int f = 0; f < 40; ++f) {
            total_sat += dsp_kernels_process(m, dc, out, DSP_FRAME_SAMPLES);
        }
        int err = abs((int)out[DSP_FRAME_SAMPLES - 1u] - 16384);
        /* Q15 BS control group has wider coefficient quantization error; others stay within <= 32 LSB */
        int limit = (m == DSP_MODE_IIR_BS_Q15) ? 512 : 32;
        check(err <= limit, "Steady-state DC gain converges cleanly to unity without divergence");
        check(total_sat == 0u, "Moderate DC step triggers zero saturation");

        /* Reset must wipe all internal filter memory to exact zero */
        dsp_kernels_reset();
        (void)dsp_kernels_process(m, zeros, out, DSP_FRAME_SAMPLES);
        int max_abs = 0;
        for (uint16_t i = 0; i < DSP_FRAME_SAMPLES; ++i) {
            int v = abs((int)out[i]);
            if (v > max_abs) max_abs = v;
        }
        check(max_abs == 0, "dsp_kernels_reset eliminates all residual state");
    }
}

static void test_full_scale_saturation_no_wraparound(void)
{
    int16_t step[DSP_FRAME_SAMPLES];
    int16_t out[DSP_FRAME_SAMPLES];

    /* Alternate full-scale square wave around passband edge to force overshoot and verify saturation */
    for (uint16_t i = 0; i < DSP_FRAME_SAMPLES; ++i) {
        step[i] = ((i / 10u) & 1u) ? 32767 : -32768;
    }

    /* High-order LP IIR Q31 exhibits Gibbs overshoot on full-scale square wave -> must saturate, never wrap */
    dsp_kernels_reset();
    uint32_t sat_lp = 0u;
    int hit_clip = 0;
    for (int f = 0; f < 16; ++f) {
        sat_lp += dsp_kernels_process(DSP_MODE_IIR_LP_Q31, step, out, DSP_FRAME_SAMPLES);
        for (uint16_t i = 0; i < DSP_FRAME_SAMPLES; ++i) {
            if (out[i] == 32767 || out[i] == -32768) {
                hit_clip = 1;
            }
        }
    }
    check(sat_lp > 0u, "Full-scale square wave triggers saturation counter on 23-ord LP IIR (proves detector works)");
    check(hit_clip == 1, "Saturated samples clamp cleanly to full-scale rails (+/-32767/-32768)");

    /* Verify polarity of full-scale positive step settles positive (no signed wrap-around to negative!) */
    for (uint16_t i = 0; i < DSP_FRAME_SAMPLES; ++i) {
        step[i] = 32767;
    }
    dsp_kernels_reset();
    for (int f = 0; f < 24; ++f) {
        (void)dsp_kernels_process(DSP_MODE_IIR_LP_Q31, step, out, DSP_FRAME_SAMPLES);
    }
    check(out[DSP_FRAME_SAMPLES - 1u] > 32000, "Full-scale +32767 step stays positive with zero signed wrap-around");
}

static double measure_tone_gain_db(uint8_t mode, double freq_hz)
{
    const int n_frames = 48; /* 6144 samples = 128 ms; measure last 16 frames (steady state) */
    const double fs = (double)DSP_FS_HZ;
    const double amp = 20000.0;
    int16_t in[DSP_FRAME_SAMPLES];
    int16_t out[DSP_FRAME_SAMPLES];

    dsp_kernels_reset();
    double p_in = 0.0;
    double p_out = 0.0;
    for (int f = 0; f < n_frames; ++f) {
        for (int i = 0; i < (int)DSP_FRAME_SAMPLES; ++i) {
            int idx = f * (int)DSP_FRAME_SAMPLES + i;
            double v = amp * sin(2.0 * M_PI * freq_hz * (double)idx / fs);
            in[i] = (int16_t)llround(v);
        }
        (void)dsp_kernels_process(mode, in, out, DSP_FRAME_SAMPLES);
        if (f >= 32) {
            for (int i = 0; i < (int)DSP_FRAME_SAMPLES; ++i) {
                p_in  += (double)in[i]  * (double)in[i];
                p_out += (double)out[i] * (double)out[i];
            }
        }
    }
    if (p_out < 1e-12) {
        return -120.0;
    }
    return 10.0 * log10(p_out / p_in);
}

static void test_frequency_response_constraints(void)
{
    /* Stopband 3260 Hz rejection */
    double g_bs_q31  = measure_tone_gain_db(DSP_MODE_IIR_BS_Q31, 3260.0);
    double g_bs_q15  = measure_tone_gain_db(DSP_MODE_IIR_BS_Q15, 3260.0);
    double g_lp_q31  = measure_tone_gain_db(DSP_MODE_IIR_LP_Q31, 3260.0);
    double g_fir_lp  = measure_tone_gain_db(DSP_MODE_FIR_LP_Q15, 3260.0);
    double g_fir_bs  = measure_tone_gain_db(DSP_MODE_FIR_BS_Q15, 3260.0);

    printf("  [3260 Hz Stopband] BS_Q31=%.1f dB, BS_Q15=%.1f dB, LP_Q31=%.1f dB, FIR_LP=%.1f dB, FIR_BS=%.1f dB\n",
           g_bs_q31, g_bs_q15, g_lp_q31, g_fir_lp, g_fir_bs);

    check(g_bs_q31 < -75.0, "BS IIR Q31 achieves >75 dB steady-state rejection at 3260 Hz");
    check(g_bs_q31 < g_bs_q15 - 10.0, "BS IIR Q31 beats Q15 control group by >10 dB (pole sensitivity proof)");
    check(g_lp_q31 < -45.0, "23-ord LP IIR Q31 meets >=45 dB stopband spec at 3260 Hz");
    check(g_fir_lp < -50.0, "241-tap LP FIR Q15 meets >=50 dB stopband spec at 3260 Hz");
    check(g_fir_bs < -50.0, "529-tap BS FIR Q15 meets >=50 dB stopband spec at 3260 Hz");

    /* Passband 1000 Hz unity preservation (< 0.5 dB ripple) */
    for (uint8_t m = 1; m < DSP_MODE_COUNT; ++m) {
        double gp = measure_tone_gain_db(m, 1000.0);
        check(fabs(gp) < 0.5, "Passband 1000 Hz ripple stays within +/-0.5 dB");
    }

    /* High-frequency speech band (5000 Hz): Bandstop preserves, Lowpass attenuates */
    double hf_bs = measure_tone_gain_db(DSP_MODE_IIR_BS_Q31, 5000.0);
    double hf_lp = measure_tone_gain_db(DSP_MODE_IIR_LP_Q31, 5000.0);
    check(fabs(hf_bs) < 0.5, "Bandstop Q31 preserves 5000 Hz high-frequency speech band");
    check(hf_lp < -60.0, "Lowpass Q31 strongly attenuates 5000 Hz band");
}

int main(void)
{
    printf("Running STM32F103 DSP C11 Boundary & Fault-Injection Suite...\n");
    test_crc16_standard_vector();
    test_protocol_fault_injection();
    test_kernel_defensive_boundaries();
    test_state_reset_and_dc_gain();
    test_full_scale_saturation_no_wraparound();
    test_frequency_response_constraints();
    printf("ALL %d C11 BOUNDARY CHECKS PASSED!\n", g_pass);
    return 0;
}
