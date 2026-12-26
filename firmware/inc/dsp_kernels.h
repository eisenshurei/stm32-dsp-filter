#ifndef DSP_KERNELS_H
#define DSP_KERNELS_H

#include <stdint.h>

typedef enum {
    DSP_MODE_BYPASS      = 0u,
    DSP_MODE_IIR_BS_F32  = 1u,
    DSP_MODE_IIR_BS_Q31  = 2u,
    DSP_MODE_IIR_BS_Q15  = 3u,
    DSP_MODE_IIR_LP_Q31  = 4u,
    DSP_MODE_FIR_LP_Q15  = 5u,
    DSP_MODE_FIR_LP_F32  = 6u,
    DSP_MODE_FIR_BS_Q15  = 7u,
    DSP_MODE_COUNT       = 8u
} dsp_mode_t;

/* Reset all internal filter delay states to zero. */
void dsp_kernels_reset(void);

/* Process one PCM frame of n samples (n <= DSP_FRAME_SAMPLES).
   Returns saturation event count during this frame. */
uint16_t dsp_kernels_process(uint8_t mode, const int16_t *in, int16_t *out, uint16_t n);

/* Short ASCII label (<= 11 chars) for OLED readout. */
const char *dsp_mode_short_name(uint8_t mode);

#endif /* DSP_KERNELS_H */
