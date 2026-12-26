#include <stdio.h>
#include <string.h>
#include "stm32f10x.h"
#include "dsp_coeffs.h"
#include "dsp_kernels.h"
#include "dsp_protocol.h"
#include "oled_i2c.h"

/*
 * STM32F103C8T6 (72 MHz, Cortex-M3 without FPU) Real-Time Fixed-Point DSP HIL Firmware
 * - USART1 @ 921600 bps with Circular RX DMA (DMA1_Ch5) + Zero-Wait TX DMA (DMA1_Ch4)
 * - CRC-16/CCITT-FALSE framed binary protocol (128 int16 PCM samples/frame)
 * - Hardware-chained 32-bit TIM2(Master)->TIM3(Slave) @ 72 MHz single-cycle profiler (13.89 ns)
 *   (debug-independent: works identically with or without ST-Link trace session active)
 * - Auto-detected 0.96" SSD1306 OLED live telemetry on PB8/PB9 (outside timed window)
 */

#define FW_VER_MAJOR        2u
#define FW_VER_MINOR        0u
#define UART_BAUDRATE       921600u
#define RX_RING_SIZE        1024u
#define RX_RING_MASK        (RX_RING_SIZE - 1u)

static uint8_t s_rx_ring[RX_RING_SIZE];
static uint8_t s_tx_buf[280];
static uint8_t s_tx_busy = 0u;

static dsp_parser_t s_parser;
static dsp_req_t    s_req;

static uint8_t  s_active_mode  = DSP_MODE_IIR_BS_Q31;
static uint8_t  s_oled_present = 0u;
static uint32_t s_frame_count  = 0u;
static uint32_t s_total_sat    = 0u;
static uint32_t s_last_cycles  = 0u;
static uint16_t s_last_in_n    = DSP_FRAME_SAMPLES;

static int16_t s_in_pcm[DSP_FRAME_SAMPLES];
static int16_t s_out_pcm[DSP_FRAME_SAMPLES];
static uint8_t s_rsp_pay[DSP_PROTO_MAX_PAY];

static void hw_timer32_init(void)
{
    /* APB1 = 36 MHz (div2) => TIM2/TIM3 clock = 2 * 36 MHz = 72 MHz (1 tick = 1 CPU cycle) */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM3, ENABLE);

    TIM2->CR1  = 0u;
    TIM3->CR1  = 0u;

    /* TIM2: lower 16 bits, PSC=0, ARR=0xFFFF, MMS=010 (Update -> TRGO) */
    TIM2->PSC  = 0u;
    TIM2->ARR  = 0xFFFFu;
    TIM2->CNT  = 0u;
    TIM2->CR2  = TIM_CR2_MMS_1;
    TIM2->EGR  = TIM_EGR_UG;

    /* TIM3: upper 16 bits, Slave External Clock Mode 1 (SMS=111) from ITR1=TIM2 (TS=001) */
    TIM3->PSC  = 0u;
    TIM3->ARR  = 0xFFFFu;
    TIM3->CNT  = 0u;
    TIM3->SMCR = TIM_SMCR_SMS_2 | TIM_SMCR_SMS_1 | TIM_SMCR_SMS_0 | TIM_SMCR_TS_0;
    TIM3->EGR  = TIM_EGR_UG;

    /* Start slave first, then master */
    TIM3->CR1  = TIM_CR1_CEN;
    TIM2->CR1  = TIM_CR1_CEN;
}

static inline uint32_t hw_cycles_now(void)
{
    uint16_t hi1, lo, hi2;
    do {
        hi1 = TIM3->CNT;
        lo  = TIM2->CNT;
        hi2 = TIM3->CNT;
    } while (hi1 != hi2);
    return ((uint32_t)hi1 << 16) | (uint32_t)lo;
}

static void led_init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin   = GPIO_Pin_13;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOC, &gpio);
    GPIO_SetBits(GPIOC, GPIO_Pin_13);
}

static void led_toggle(void)
{
    if (GPIO_ReadOutputDataBit(GPIOC, GPIO_Pin_13) == Bit_SET) {
        GPIO_ResetBits(GPIOC, GPIO_Pin_13);
    } else {
        GPIO_SetBits(GPIOC, GPIO_Pin_13);
    }
}

static void usart1_dma_init(uint32_t baudrate)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin   = GPIO_Pin_10;
    gpio.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    USART_InitTypeDef usart;
    usart.USART_BaudRate            = baudrate;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &usart);

    /* Configure DMA1_Channel5 for USART1_RX circular ring buffer */
    DMA_DeInit(DMA1_Channel5);
    DMA_InitTypeDef dma_rx;
    dma_rx.DMA_PeripheralBaseAddr = (uint32_t)&USART1->DR;
    dma_rx.DMA_MemoryBaseAddr     = (uint32_t)s_rx_ring;
    dma_rx.DMA_DIR                = DMA_DIR_PeripheralSRC;
    dma_rx.DMA_BufferSize         = RX_RING_SIZE;
    dma_rx.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma_rx.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma_rx.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma_rx.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
    dma_rx.DMA_Mode               = DMA_Mode_Circular;
    dma_rx.DMA_Priority           = DMA_Priority_VeryHigh;
    dma_rx.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel5, &dma_rx);
    DMA_Cmd(DMA1_Channel5, ENABLE);

    /* Enable USART1 DMA RX & TX requests */
    USART_DMACmd(USART1, USART_DMAReq_Rx | USART_DMAReq_Tx, ENABLE);
    USART_Cmd(USART1, ENABLE);
}

static void uart_tx_wait(void)
{
    if (!s_tx_busy) {
        return;
    }
    while (DMA_GetFlagStatus(DMA1_FLAG_TC4) == RESET) {}
    DMA_ClearFlag(DMA1_FLAG_TC4);
    DMA_Cmd(DMA1_Channel4, DISABLE);
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET) {}
    s_tx_busy = 0u;
}

static void uart_tx_send_dma(uint16_t len)
{
    DMA_DeInit(DMA1_Channel4);
    DMA_InitTypeDef dma_tx;
    dma_tx.DMA_PeripheralBaseAddr = (uint32_t)&USART1->DR;
    dma_tx.DMA_MemoryBaseAddr     = (uint32_t)s_tx_buf;
    dma_tx.DMA_DIR                = DMA_DIR_PeripheralDST;
    dma_tx.DMA_BufferSize         = len;
    dma_tx.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma_tx.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma_tx.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma_tx.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
    dma_tx.DMA_Mode               = DMA_Mode_Normal;
    dma_tx.DMA_Priority           = DMA_Priority_High;
    dma_tx.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel4, &dma_tx);
    USART_ClearFlag(USART1, USART_FLAG_TC);
    DMA_ClearFlag(DMA1_FLAG_TC4);
    s_tx_busy = 1u;
    DMA_Cmd(DMA1_Channel4, ENABLE);
}

static void oled_refresh(void)
{
    if (!s_oled_present) {
        return;
    }
    char line[40];
    oled_draw_line(0u, "STM32F103 DSPHIL");

    snprintf(line, sizeof(line), "M%u:%-13s", (unsigned)s_active_mode, dsp_mode_short_name(s_active_mode));
    oled_draw_line(1u, line);

    uint32_t denom = (s_last_in_n > 0u) ? (uint32_t)s_last_in_n : (uint32_t)DSP_FRAME_SAMPLES;
    uint32_t cyc_per_s = s_last_cycles / denom;
    /* 48 kHz @ 72 MHz => 1500 cycles/sample = 100.0% CPU; cpu_x10 = cyc_per_s * 1000 / 1500 = cyc_per_s * 2 / 3 */
    uint32_t cpu_x10 = (cyc_per_s * 2u + 1u) / 3u;
    uint32_t cyc_disp = (cyc_per_s > 99999u) ? 99999u : cyc_per_s;
    uint32_t cpu_int  = (cpu_x10 / 10u > 999u) ? 999u : (cpu_x10 / 10u);
    snprintf(line, sizeof(line), "C:%5lu %3lu.%1lu%%",
             (unsigned long)cyc_disp, (unsigned long)cpu_int, (unsigned long)(cpu_x10 % 10u));
    oled_draw_line(2u, line);

    snprintf(line, sizeof(line), "F:%5lu S:%4lu",
             (unsigned long)s_frame_count, (unsigned long)s_total_sat);
    oled_draw_line(3u, line);
}

static void handle_request(const dsp_req_t *req)
{
    uart_tx_wait();

    if (req->cmd == DSP_CMD_GET_INFO) {
        uint32_t sysclk = SystemCoreClock;
        s_rsp_pay[0]  = FW_VER_MAJOR;
        s_rsp_pay[1]  = FW_VER_MINOR;
        s_rsp_pay[2]  = s_oled_present;
        s_rsp_pay[3]  = s_active_mode;
        s_rsp_pay[4]  = (uint8_t)(sysclk & 0xFFu);
        s_rsp_pay[5]  = (uint8_t)((sysclk >> 8) & 0xFFu);
        s_rsp_pay[6]  = (uint8_t)((sysclk >> 16) & 0xFFu);
        s_rsp_pay[7]  = (uint8_t)((sysclk >> 24) & 0xFFu);
        s_rsp_pay[8]  = (uint8_t)(DSP_FRAME_SAMPLES & 0xFFu);
        s_rsp_pay[9]  = (uint8_t)((DSP_FRAME_SAMPLES >> 8) & 0xFFu);
        s_rsp_pay[10] = (uint8_t)DSP_MODE_COUNT;
        s_rsp_pay[11] = 0u;
        uint16_t n = dsp_build_rsp(s_tx_buf, DSP_RSP_INFO, s_rsp_pay, 12u);
        uart_tx_send_dma(n);
        return;
    }

    if (req->cmd == DSP_CMD_SET_MODE && req->len >= 1u) {
        uint8_t new_mode = req->payload[0];
        uint8_t status = 0u;
        if (new_mode < DSP_MODE_COUNT) {
            s_active_mode = new_mode;
            dsp_kernels_reset();
            s_frame_count = 0u;
            s_total_sat   = 0u;
            s_last_cycles = 0u;
            s_last_in_n   = DSP_FRAME_SAMPLES;
            oled_refresh();
        } else {
            status = 1u;
        }
        s_rsp_pay[0] = s_active_mode;
        s_rsp_pay[1] = status;
        s_rsp_pay[2] = 0u;
        s_rsp_pay[3] = 0u;
        uint16_t n = dsp_build_rsp(s_tx_buf, DSP_RSP_MODE_ACK, s_rsp_pay, 4u);
        uart_tx_send_dma(n);
        return;
    }

    if (req->cmd == DSP_CMD_PROC_FRAME
        && req->len >= 4u
        && req->len <= (uint16_t)(2u + DSP_FRAME_SAMPLES * 2u)
        && ((req->len & 1u) == 0u)) {
        uint16_t seq = (uint16_t)req->payload[0] | ((uint16_t)req->payload[1] << 8);
        uint16_t n_in = (uint16_t)((req->len - 2u) >> 1);
        uint16_t n_out = 0u;
        memcpy(s_in_pcm, &req->payload[2], (size_t)n_in * sizeof(int16_t));

        /* Hardware single-cycle timing strictly around DSP kernel (TIM2->TIM3 @ 72 MHz) */
        uint32_t t0 = hw_cycles_now();
        uint16_t sat_cnt = dsp_kernels_process_ex(s_active_mode, s_in_pcm, s_out_pcm, n_in, &n_out);
        uint32_t dt = hw_cycles_now() - t0;

        s_last_cycles = dt;
        s_last_in_n   = n_in;
        s_frame_count++;
        s_total_sat += sat_cnt;

        s_rsp_pay[0] = (uint8_t)(seq & 0xFFu);
        s_rsp_pay[1] = (uint8_t)((seq >> 8) & 0xFFu);
        s_rsp_pay[2] = s_active_mode;
        s_rsp_pay[3] = (sat_cnt > 0u) ? 1u : 0u;
        s_rsp_pay[4] = (uint8_t)(dt & 0xFFu);
        s_rsp_pay[5] = (uint8_t)((dt >> 8) & 0xFFu);
        s_rsp_pay[6] = (uint8_t)((dt >> 16) & 0xFFu);
        s_rsp_pay[7] = (uint8_t)((dt >> 24) & 0xFFu);
        s_rsp_pay[8] = (uint8_t)(sat_cnt & 0xFFu);
        s_rsp_pay[9] = (uint8_t)((sat_cnt >> 8) & 0xFFu);
        if (n_out > 0u) {
            memcpy(&s_rsp_pay[10], s_out_pcm, (size_t)n_out * sizeof(int16_t));
        }

        uint16_t n = dsp_build_rsp(s_tx_buf, DSP_RSP_FRAME_OUT, s_rsp_pay, (uint16_t)(10u + n_out * 2u));
        uart_tx_send_dma(n);

        if ((s_frame_count & 63u) == 1u) {
            led_toggle();
            oled_refresh();
        }
        return;
    }

    s_rsp_pay[0] = req->cmd;
    s_rsp_pay[1] = 0xEEu;
    uint16_t n = dsp_build_rsp(s_tx_buf, DSP_RSP_ERR, s_rsp_pay, 2u);
    uart_tx_send_dma(n);
}

int main(void)
{
    SystemCoreClockUpdate();
    hw_timer32_init();
    led_init();
    dsp_kernels_reset();
    dsp_parser_init(&s_parser);

    s_oled_present = (uint8_t)(oled_init() ? 1u : 0u);
    oled_refresh();

    usart1_dma_init(UART_BAUDRATE);

    uint16_t rx_rd = 0u;
    while (1) {
        uint16_t rx_wr = (uint16_t)(RX_RING_SIZE - DMA_GetCurrDataCounter(DMA1_Channel5)) & RX_RING_MASK;
        while (rx_rd != rx_wr) {
            uint8_t b = s_rx_ring[rx_rd];
            rx_rd = (uint16_t)((rx_rd + 1u) & RX_RING_MASK);
            if (dsp_parser_feed(&s_parser, b, &s_req)) {
                handle_request(&s_req);
            }
        }
    }
}
