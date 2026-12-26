/*
 * Native C11 boundary, fault-injection, CMSIS-DSP parity, and multi-rate verification suite.
 * Compiles the exact same firmware/src/dsp_kernels.c, firmware/src/dsp_protocol.c, and
 * official ARM CMSIS-DSP sources on the host under -Wall -Wextra -Werror -fsanitize=address,undefined.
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
    uint16_t out_n = 999u;
    memset(in, 0, sizeof(in));
    memset(out, 0x5A, sizeof(out));

    check(dsp_kernels_process_ex(DSP_MODE_IIR_BS_Q31, NULL, out, DSP_FRAME_SAMPLES, &out_n) == 0u && out_n == 0u,
          "NULL input pointer handled safely");
    check(dsp_kernels_process_ex(DSP_MODE_IIR_BS_Q31, in, NULL, DSP_FRAME_SAMPLES, &out_n) == 0u && out_n == 0u,
          "NULL output pointer handled safely");
    check(dsp_kernels_process_ex(DSP_MODE_IIR_BS_Q31, in, out, 0u, &out_n) == 0u && out_n == 0u,
          "Zero sample count handled safely");

    /* Oversized n must clamp to DSP_FRAME_SAMPLES without ASan overflow */
    for (uint16_t i = 0; i < DSP_FRAME_SAMPLES; ++i) {
        in[i] = (int16_t)(i * 100 - 6400);
    }
    dsp_kernels_reset();
    (void)dsp_kernels_process_ex(DSP_MODE_BYPASS, in, out, (uint16_t)(DSP_FRAME_SAMPLES + 64u), &out_n);
    check(out_n == DSP_FRAME_SAMPLES && memcmp(in, out, sizeof(in)) == 0,
          "Oversized frame length clamps safely to DSP_FRAME_SAMPLES");

    /* Invalid mode falls back safely to bypass */
    memset(out, 0, sizeof(out));
    (void)dsp_kernels_process(0xFEu, in, out, DSP_FRAME_SAMPLES);
    check(memcmp(in, out, sizeof(in)) == 0, "Invalid mode ID safely falls back to bypass");
    check(strcmp(dsp_mode_short_name(0xFEu), "UNKNOWN") == 0, "Invalid mode name returns UNKNOWN");
    check(dsp_mode_decim_factor(DSP_MODE_DEC3_FIRLP241) == 3u && dsp_mode_decim_factor(DSP_MODE_IIR_BS_Q31) == 1u,
          "Decimation factor metadata matches multi-rate vs 1:1 modes");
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
        uint16_t frm_in = (dsp_mode_decim_factor(m) == 3u) ? DSP_DECIM_FRAME_IN : DSP_FRAME_SAMPLES;
        int n_frames = (dsp_mode_decim_factor(m) == 3u) ? 60 : 40;
        uint16_t out_n = 0u;
        dsp_kernels_reset();
        uint32_t total_sat = 0u;
        for (int f = 0; f < n_frames; ++f) {
            total_sat += dsp_kernels_process_ex(m, dc, out, frm_in, &out_n);
        }
        check(out_n == frm_in / dsp_mode_decim_factor(m), "DC steady-state output sample count matches rate");
        int err = abs((int)out[out_n - 1u] - 16384);
        int limit = (m == DSP_MODE_IIR_BS_Q15) ? 512 : 32;
        check(err <= limit, "Steady-state DC gain converges cleanly to unity without divergence");
        check(total_sat == 0u, "Moderate DC step triggers zero saturation");

        /* Reset must wipe all internal filter memory to exact zero */
        dsp_kernels_reset();
        (void)dsp_kernels_process_ex(m, zeros, out, frm_in, &out_n);
        int max_abs = 0;
        for (uint16_t i = 0; i < out_n; ++i) {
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

    for (uint16_t i = 0; i < DSP_FRAME_SAMPLES; ++i) {
        step[i] = ((i / 10u) & 1u) ? 32767 : -32768;
    }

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
    check(sat_lp > 0u, "Full-scale square wave triggers saturation counter on 23-ord LP IIR");
    check(hit_clip == 1, "Saturated samples clamp cleanly to full-scale rails (+/-32767/-32768)");

    for (uint16_t i = 0; i < DSP_FRAME_SAMPLES; ++i) {
        step[i] = 32767;
    }
    dsp_kernels_reset();
    for (int f = 0; f < 24; ++f) {
        (void)dsp_kernels_process(DSP_MODE_IIR_LP_Q31, step, out, DSP_FRAME_SAMPLES);
    }
    check(out[DSP_FRAME_SAMPLES - 1u] > 32000, "Full-scale +32767 step stays positive with zero signed wrap-around");
}

static void test_cmsis_dsp_parity(void)
{
    const int n_frames = 32;
    int16_t in[DSP_FRAME_SAMPLES];
    int16_t out_hand[DSP_FRAME_SAMPLES];
    int16_t out_cmsis[DSP_FRAME_SAMPLES];
    int max_diff_iir = 0;
    int max_diff_fir = 0;

    /* Hand-tuned Mode 2 vs CMSIS-DSP Mode 8 */
    dsp_kernels_reset();
    for (int f = 0; f < n_frames; ++f) {
        for (int i = 0; i < (int)DSP_FRAME_SAMPLES; ++i) {
            int idx = f * (int)DSP_FRAME_SAMPLES + i;
            double v = 14000.0 * sin(2.0 * M_PI * 1000.0 * (double)idx / (double)DSP_FS_HZ)
                     +  8000.0 * sin(2.0 * M_PI * 3260.0 * (double)idx / (double)DSP_FS_HZ);
            in[i] = (int16_t)llround(v);
        }
        (void)dsp_kernels_process(DSP_MODE_IIR_BS_Q31, in, out_hand, DSP_FRAME_SAMPLES);
        (void)dsp_kernels_process(DSP_MODE_CMSIS_IIR_Q31, in, out_cmsis, DSP_FRAME_SAMPLES);
        for (int i = 0; i < (int)DSP_FRAME_SAMPLES; ++i) {
            int d = abs((int)out_hand[i] - (int)out_cmsis[i]);
            if (d > max_diff_iir) max_diff_iir = d;
        }
    }

    /* Hand-tuned Mode 5 vs CMSIS-DSP Mode 9 */
    dsp_kernels_reset();
    for (int f = 0; f < n_frames; ++f) {
        for (int i = 0; i < (int)DSP_FRAME_SAMPLES; ++i) {
            int idx = f * (int)DSP_FRAME_SAMPLES + i;
            double v = 14000.0 * sin(2.0 * M_PI * 1000.0 * (double)idx / (double)DSP_FS_HZ)
                     +  8000.0 * sin(2.0 * M_PI * 3260.0 * (double)idx / (double)DSP_FS_HZ);
            in[i] = (int16_t)llround(v);
        }
        (void)dsp_kernels_process(DSP_MODE_FIR_LP_Q15, in, out_hand, DSP_FRAME_SAMPLES);
        (void)dsp_kernels_process(DSP_MODE_CMSIS_FIR_Q15, in, out_cmsis, DSP_FRAME_SAMPLES);
        for (int i = 0; i < (int)DSP_FRAME_SAMPLES; ++i) {
            int d = abs((int)out_hand[i] - (int)out_cmsis[i]);
            if (d > max_diff_fir) max_diff_fir = d;
        }
    }

    printf("  [CMSIS-DSP Parity] IIR Q31 max diff = %d LSB, FIR Q15 max diff = %d LSB\n",
           max_diff_iir, max_diff_fir);
    check(max_diff_iir <= 1, "CMSIS-DSP arm_biquad_cascade_df1_q31 matches hand-tuned Q31 within <= 1 LSB");
    check(max_diff_fir <= 1, "CMSIS-DSP arm_fir_fast_q15 matches hand-tuned symmetric FIR within <= 1 LSB (zero delay skew)");
}

static void test_multirate_streaming_phase_continuity(void)
{
    /* Verify arbitrary non-multiple-of-3 chunking (3 x 128 = 384) produces exact bit-for-bit
       identical output (128 samples) to clean 4 x 96 chunking across both multi-rate modes. */
    int16_t sig[384];
    int16_t out_a[128];
    int16_t out_b[128];
    for (int i = 0; i < 384; ++i) {
        double v = 15000.0 * sin(2.0 * M_PI * 1000.0 * (double)i / (double)DSP_FS_HZ)
                 +  7000.0 * sin(2.0 * M_PI * 3260.0 * (double)i / (double)DSP_FS_HZ);
        sig[i] = (int16_t)llround(v);
    }

    const uint8_t mr_modes[2] = { DSP_MODE_DEC3_FIRLP241, DSP_MODE_DEC3_FIRBS177 };
    for (int m_idx = 0; m_idx < 2; ++m_idx) {
        uint8_t mode = mr_modes[m_idx];
        dsp_kernels_reset();
        uint16_t total_a = 0u;
        for (int f = 0; f < 3; ++f) {
            uint16_t n_out = 0u;
            (void)dsp_kernels_process_ex(mode, &sig[f * 128], &out_a[total_a], 128u, &n_out);
            total_a = (uint16_t)(total_a + n_out);
        }
        check(total_a == 128u, "3x128 non-multiple-of-3 streaming produces exact 128 decimated samples");

        dsp_kernels_reset();
        uint16_t total_b = 0u;
        for (int f = 0; f < 4; ++f) {
            uint16_t n_out = 0u;
            (void)dsp_kernels_process_ex(mode, &sig[f * 96], &out_b[total_b], 96u, &n_out);
            total_b = (uint16_t)(total_b + n_out);
        }
        check(total_b == 128u && memcmp(out_a, out_b, sizeof(out_a)) == 0,
              "Non-multiple-of-3 streaming matches multiple-of-3 chunking bit-for-bit (0 LSB)");
    }
}

static double measure_tone_gain_db(uint8_t mode, double freq_hz)
{
    const uint8_t decim = dsp_mode_decim_factor(mode);
    const uint16_t frm_in = (decim == 3u) ? DSP_DECIM_FRAME_IN : DSP_FRAME_SAMPLES;
    const int n_frames = (decim == 3u) ? 96 : 48;
    const int settle_frames = (decim == 3u) ? 64 : 32;
    const double fs = (double)DSP_FS_HZ;
    const double amp = 20000.0;
    int16_t in[DSP_FRAME_SAMPLES];
    int16_t out[DSP_FRAME_SAMPLES];

    dsp_kernels_reset();
    double p_in = 0.0;
    double p_out = 0.0;
    uint32_t cnt_in = 0u;
    uint32_t cnt_out = 0u;
    for (int f = 0; f < n_frames; ++f) {
        for (uint16_t i = 0u; i < frm_in; ++i) {
            int idx = f * (int)frm_in + (int)i;
            double v = amp * sin(2.0 * M_PI * freq_hz * (double)idx / fs);
            in[i] = (int16_t)llround(v);
        }
        uint16_t out_n = 0u;
        (void)dsp_kernels_process_ex(mode, in, out, frm_in, &out_n);
        if (f >= settle_frames) {
            for (uint16_t i = 0u; i < frm_in; ++i) {
                p_in += (double)in[i] * (double)in[i];
                cnt_in++;
            }
            for (uint16_t i = 0u; i < out_n; ++i) {
                p_out += (double)out[i] * (double)out[i];
                cnt_out++;
            }
        }
    }
    double ms_in = p_in / (double)cnt_in;
    double ms_out = p_out / (double)cnt_out;
    if (ms_out < 1e-12) {
        return -120.0;
    }
    return 10.0 * log10(ms_out / ms_in);
}

static void test_frequency_response_constraints(void)
{
    /* Stopband 3260 Hz rejection */
    double g_bs_q31    = measure_tone_gain_db(DSP_MODE_IIR_BS_Q31, 3260.0);
    double g_bs_q15    = measure_tone_gain_db(DSP_MODE_IIR_BS_Q15, 3260.0);
    double g_lp_q31    = measure_tone_gain_db(DSP_MODE_IIR_LP_Q31, 3260.0);
    double g_fir_lp    = measure_tone_gain_db(DSP_MODE_FIR_LP_Q15, 3260.0);
    double g_fir_bs    = measure_tone_gain_db(DSP_MODE_FIR_BS_Q15, 3260.0);
    double g_cmsis_iir = measure_tone_gain_db(DSP_MODE_CMSIS_IIR_Q31, 3260.0);
    double g_cmsis_fir = measure_tone_gain_db(DSP_MODE_CMSIS_FIR_Q15, 3260.0);
    double g_dec_lp    = measure_tone_gain_db(DSP_MODE_DEC3_FIRLP241, 3260.0);
    double g_dec_bs    = measure_tone_gain_db(DSP_MODE_DEC3_FIRBS177, 3260.0);

    printf("  [3260 Hz Stopband] BS_Q31=%.1f, CMSIS_IIR=%.1f, BS_Q15=%.1f, FIR_LP=%.1f, CMSIS_FIR=%.1f, DEC_LP=%.1f, DEC_BS=%.1f dB\n",
           g_bs_q31, g_cmsis_iir, g_bs_q15, g_fir_lp, g_cmsis_fir, g_dec_lp, g_dec_bs);

    check(g_bs_q31 < -75.0, "BS IIR Q31 achieves >75 dB steady-state rejection at 3260 Hz");
    check(g_cmsis_iir < -75.0, "CMSIS IIR Q31 achieves >75 dB steady-state rejection at 3260 Hz");
    check(g_bs_q31 < g_bs_q15 - 10.0, "BS IIR Q31 beats Q15 control group by >10 dB (pole sensitivity proof)");
    check(g_lp_q31 < -45.0, "23-ord LP IIR Q31 meets >=45 dB stopband spec at 3260 Hz");
    check(g_fir_lp < -50.0, "241-tap LP FIR Q15 meets >=50 dB stopband spec at 3260 Hz");
    check(g_cmsis_fir < -50.0, "CMSIS 241-tap LP FIR Q15 meets >=50 dB stopband spec at 3260 Hz");
    check(g_fir_bs < -50.0, "529-tap BS FIR Q15 meets >=50 dB stopband spec at 3260 Hz");
    check(g_dec_lp < -60.0, "Multi-rate Dec3 + 16k 241-tap LP FIR achieves >60 dB rejection at 3260 Hz");
    check(g_dec_bs < -50.0, "Multi-rate Dec3 + 16k 177-tap BS FIR achieves >50 dB rejection at 3260 Hz");

    /* Passband 1000 Hz unity preservation (< 0.5 dB ripple) across all active modes */
    for (uint8_t m = 1; m < DSP_MODE_COUNT; ++m) {
        double gp = measure_tone_gain_db(m, 1000.0);
        check(fabs(gp) < 0.5, "Passband 1000 Hz ripple stays within +/-0.5 dB");
    }

    /* High-frequency speech band (5000 Hz): Bandstop preserves, Lowpass attenuates */
    double hf_bs     = measure_tone_gain_db(DSP_MODE_IIR_BS_Q31, 5000.0);
    double hf_lp     = measure_tone_gain_db(DSP_MODE_IIR_LP_Q31, 5000.0);
    double hf_dec_bs = measure_tone_gain_db(DSP_MODE_DEC3_FIRBS177, 5000.0);
    double hf_dec_lp = measure_tone_gain_db(DSP_MODE_DEC3_FIRLP241, 5000.0);
    check(fabs(hf_bs) < 0.5, "Bandstop Q31 preserves 5000 Hz high-frequency speech band");
    check(hf_lp < -60.0, "Lowpass Q31 strongly attenuates 5000 Hz band");
    check(fabs(hf_dec_bs) < 0.5, "Multi-rate 16 kHz Bandstop preserves 5000 Hz wideband speech");
    check(hf_dec_lp < -60.0, "Multi-rate 16 kHz Lowpass strongly attenuates 5000 Hz band");

    /* Anti-aliasing proof: 10 kHz tone (> 8 kHz Nyquist of 16 kHz) would alias to 6 kHz without decimation LPF */
    double alias_lp = measure_tone_gain_db(DSP_MODE_DEC3_FIRLP241, 10000.0);
    double alias_bs = measure_tone_gain_db(DSP_MODE_DEC3_FIRBS177, 10000.0);
    printf("  [Anti-Aliasing 10 kHz -> 16 kHz] DEC_LP=%.1f dB, DEC_BS=%.1f dB\n", alias_lp, alias_bs);
    check(alias_lp < -65.0, "Multi-rate Dec3+LP suppresses 10 kHz out-of-band aliasing tone by >65 dB");
    check(alias_bs < -65.0, "Multi-rate Dec3+BS suppresses 10 kHz out-of-band aliasing tone by >65 dB");
}

int main(void)
{
    printf("Running STM32F103 DSP v2.0 C11 Boundary, CMSIS-DSP & Multi-Rate Suite...\n");
    test_crc16_standard_vector();
    test_protocol_fault_injection();
    test_kernel_defensive_boundaries();
    test_state_reset_and_dc_gain();
    test_full_scale_saturation_no_wraparound();
    test_cmsis_dsp_parity();
    test_multirate_streaming_phase_continuity();
    test_frequency_response_constraints();
    printf("ALL %d C11 BOUNDARY CHECKS PASSED!\n", g_pass);
    return 0;
}
