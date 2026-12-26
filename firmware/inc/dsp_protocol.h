#ifndef DSP_PROTOCOL_H
#define DSP_PROTOCOL_H

#include <stdint.h>

#define DSP_SOF_HOST_0      0x55u
#define DSP_SOF_HOST_1      0xAAu
#define DSP_SOF_MCU_0       0xAAu
#define DSP_SOF_MCU_1       0x55u

#define DSP_CMD_GET_INFO    0x01u
#define DSP_CMD_SET_MODE    0x02u
#define DSP_CMD_PROC_FRAME  0x03u

#define DSP_RSP_INFO        0x81u
#define DSP_RSP_MODE_ACK    0x82u
#define DSP_RSP_FRAME_OUT   0x83u
#define DSP_RSP_ERR         0xFFu

#define DSP_PROTO_MAX_PAY   268u

typedef struct {
    uint8_t  cmd;
    uint16_t len;
    uint8_t  payload[DSP_PROTO_MAX_PAY];
} dsp_req_t;

typedef struct {
    uint8_t  state;
    uint8_t  cmd;
    uint16_t len;
    uint16_t idx;
    uint16_t crc_calc;
    uint16_t crc_rx;
    uint8_t  payload[DSP_PROTO_MAX_PAY];
} dsp_parser_t;

uint16_t dsp_crc16_update(uint16_t crc, uint8_t b);
uint16_t dsp_crc16_buf(const uint8_t *data, uint32_t len);

void dsp_parser_init(dsp_parser_t *p);
int  dsp_parser_feed(dsp_parser_t *p, uint8_t byte, dsp_req_t *out);

/* Build framed response into dst. Returns total bytes written. */
uint16_t dsp_build_rsp(uint8_t *dst, uint8_t rsp_type, const uint8_t *payload, uint16_t pay_len);

#endif /* DSP_PROTOCOL_H */
