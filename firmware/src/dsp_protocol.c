#include "dsp_protocol.h"
#include <string.h>

enum {
    ST_SOF0 = 0,
    ST_SOF1,
    ST_CMD,
    ST_LEN0,
    ST_LEN1,
    ST_PAY,
    ST_CRC0,
    ST_CRC1
};

uint16_t dsp_crc16_update(uint16_t crc, uint8_t b)
{
    crc ^= (uint16_t)((uint16_t)b << 8);
    for (uint8_t i = 0; i < 8u; ++i) {
        if (crc & 0x8000u) {
            crc = (uint16_t)((crc << 1) ^ 0x1021u);
        } else {
            crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

uint16_t dsp_crc16_buf(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFFu;
    for (uint32_t i = 0; i < len; ++i) {
        crc = dsp_crc16_update(crc, data[i]);
    }
    return crc;
}

void dsp_parser_init(dsp_parser_t *p)
{
    memset(p, 0, sizeof(*p));
    p->state = ST_SOF0;
}

int dsp_parser_feed(dsp_parser_t *p, uint8_t byte, dsp_req_t *out)
{
    switch (p->state) {
    case ST_SOF0:
        if (byte == DSP_SOF_HOST_0) {
            p->state = ST_SOF1;
        }
        break;
    case ST_SOF1:
        if (byte == DSP_SOF_HOST_1) {
            p->state = ST_CMD;
        } else if (byte != DSP_SOF_HOST_0) {
            p->state = ST_SOF0;
        }
        break;
    case ST_CMD:
        p->cmd = byte;
        p->crc_calc = dsp_crc16_update(0xFFFFu, byte);
        p->state = ST_LEN0;
        break;
    case ST_LEN0:
        p->len = (uint16_t)byte;
        p->crc_calc = dsp_crc16_update(p->crc_calc, byte);
        p->state = ST_LEN1;
        break;
    case ST_LEN1:
        p->len |= (uint16_t)((uint16_t)byte << 8);
        p->crc_calc = dsp_crc16_update(p->crc_calc, byte);
        if (p->len > DSP_PROTO_MAX_PAY) {
            p->state = ST_SOF0;
        } else if (p->len == 0u) {
            p->state = ST_CRC0;
        } else {
            p->idx = 0u;
            p->state = ST_PAY;
        }
        break;
    case ST_PAY:
        p->payload[p->idx++] = byte;
        p->crc_calc = dsp_crc16_update(p->crc_calc, byte);
        if (p->idx >= p->len) {
            p->state = ST_CRC0;
        }
        break;
    case ST_CRC0:
        p->crc_rx = (uint16_t)byte;
        p->state = ST_CRC1;
        break;
    case ST_CRC1:
        p->crc_rx |= (uint16_t)((uint16_t)byte << 8);
        p->state = ST_SOF0;
        if (p->crc_rx == p->crc_calc) {
            out->cmd = p->cmd;
            out->len = p->len;
            if (p->len > 0u) {
                memcpy(out->payload, p->payload, p->len);
            }
            return 1;
        }
        break;
    default:
        p->state = ST_SOF0;
        break;
    }
    return 0;
}

uint16_t dsp_build_rsp(uint8_t *dst, uint8_t rsp_type, const uint8_t *payload, uint16_t pay_len)
{
    if (dst == NULL || pay_len > DSP_PROTO_MAX_PAY || (pay_len > 0u && payload == NULL)) {
        return 0u;
    }
    dst[0] = DSP_SOF_MCU_0;
    dst[1] = DSP_SOF_MCU_1;
    dst[2] = rsp_type;
    dst[3] = (uint8_t)(pay_len & 0xFFu);
    dst[4] = (uint8_t)((pay_len >> 8) & 0xFFu);
    if (pay_len > 0u && payload != NULL) {
        memcpy(&dst[5], payload, pay_len);
    }
    uint16_t crc = dsp_crc16_buf(&dst[2], (uint32_t)(3u + pay_len));
    dst[5u + pay_len] = (uint8_t)(crc & 0xFFu);
    dst[6u + pay_len] = (uint8_t)((crc >> 8) & 0xFFu);
    return (uint16_t)(7u + pay_len);
}
