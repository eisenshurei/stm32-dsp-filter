#ifndef DSP_KERNELS_H
#define DSP_KERNELS_H

#include <stdint.h>

typedef enum {
    DSP_MODE_BYPASS        = 0u,
    DSP_MODE_IIR_BS_F32    = 1u,
    DSP_MODE_IIR_BS_Q31    = 2u,
    DSP_MODE_IIR_BS_Q15    = 3u,
    DSP_MODE_IIR_LP_Q31    = 4u,
    DSP_MODE_FIR_LP_Q15    = 5u,
    DSP_MODE_FIR_LP_F32    = 6u,
    DSP_MODE_FIR_BS_Q15    = 7u,
    DSP_MODE_CMSIS_IIR_Q31 = 8u,
    DSP_MODE_CMSIS_FIR_Q15 = 9u,
    DSP_MODE_DEC3_FIRLP241 = 10u,
    DSP_MODE_DEC3_FIRBS177 = 11u,
    DSP_MODE_COUNT         = 12u
} dsp_mode_t;

/* Reset all internal filter delay states and multi-rate phase to zero. */
void dsp_kernels_reset(void);

/* Process one PCM frame of n_in samples (n_in <= DSP_FRAME_SAMPLES).
   Writes actual output sample count to *out_n (equals n_in for 1:1 modes,
   or decimated sample count for multi-rate modes).
   Returns saturation event count during this frame. */
uint16_t dsp_kernels_process_ex(
    uint8_t mode,
    const int16_t *in,
    int16_t *out,
    uint16_t n_in,
    uint16_t *out_n);

/* Backward-compatible wrapper for 1:1 modes. */
uint16_t dsp_kernels_process(uint8_t mode, const int16_t *in, int16_t *out, uint16_t n);

/* Decimation factor for a given mode (3 for multi-rate 48k->16k modes, 1 otherwise). */
uint8_t dsp_mode_decim_factor(uint8_t mode);

/* Short ASCII label (<= 13 chars) for OLED readout. */
const char *dsp_mode_short_name(uint8_t mode);

#endif /* DSP_KERNELS_H */
