#include "bsp_ws2812.h"

#include "misc.h"
#include "stm32f4xx.h"
#include "stm32f4xx_dma.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_tim.h"

#include <stddef.h>

/*
 * 时序（TIM8 挂在 APB2，定时器时钟 168MHz，PSC = 0）：
 *   bit 周期 = 210 count = 1.25us
 *   CC1 @ 2         置高
 *   CC2 @ 2 + 59    T0H = 0.35us，数据为 0 的 bit 在此拉低
 *   CC3 @ 2 + 126   T1H = 0.75us，全部拉低
 * DMA 响应延迟对三个边沿基本一致，高电平宽度不受影响。
 *
 * 关于 STM32F40x 勘误“DMA2 同时处理 AHB 与 APB2 外设时，AHB 侧传输可能被重复执行”：
 * 这里 AHB 侧只写 BSRR，同一个置位/复位字重复写入没有副作用，因此不受影响。
 *
 * 复位间隔计时依赖 DWT->CYCCNT（由 bsp_delay_init() 启动）。
 */
#define WS2812_TIM                 TIM8
#define WS2812_TIM_ARR             (210U - 1U)
#define WS2812_CCR_SET             2U
#define WS2812_CCR_T0H             (WS2812_CCR_SET + 59U)
#define WS2812_CCR_T1H             (WS2812_CCR_SET + 126U)
#define WS2812_TIM_DMA_SRC         (TIM_DMA_CC1 | TIM_DMA_CC2 | TIM_DMA_CC3)

#define WS2812_DMA_CHANNEL         DMA_Channel_7
#define WS2812_STREAM_SET          DMA2_Stream2   /* TIM8_CH1 */
#define WS2812_STREAM_DATA         DMA2_Stream3   /* TIM8_CH2 */
#define WS2812_STREAM_RESET        DMA2_Stream4   /* TIM8_CH3，完成中断 */
#define WS2812_FLAGS_SET           (DMA_FLAG_TCIF2 | DMA_FLAG_HTIF2 | DMA_FLAG_TEIF2 | DMA_FLAG_DMEIF2 | DMA_FLAG_FEIF2)
#define WS2812_FLAGS_DATA          (DMA_FLAG_TCIF3 | DMA_FLAG_HTIF3 | DMA_FLAG_TEIF3 | DMA_FLAG_DMEIF3 | DMA_FLAG_FEIF3)
#define WS2812_FLAGS_RESET         (DMA_FLAG_TCIF4 | DMA_FLAG_HTIF4 | DMA_FLAG_TEIF4 | DMA_FLAG_DMEIF4 | DMA_FLAG_FEIF4)
#define WS2812_DMA_IRQN            DMA2_Stream4_IRQn
#define WS2812_DMA_IRQ_PRIO        6U

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    uint32_t gpio_rcc;
} ws2812_lane_hw_t;

static const ws2812_lane_hw_t s_lane_hw[BSP_WS2812_LANE_MAX] = {
    [BSP_WS2812_LANE_1] = { GPIOE, GPIO_Pin_5, RCC_AHB1Periph_GPIOE },
    [BSP_WS2812_LANE_2] = { GPIOE, GPIO_Pin_6, RCC_AHB1Periph_GPIOE },
};

/* DMA 源数据：置高字 / 全部拉低字（随当前 lane 改写） */
static volatile uint32_t s_set_word;
static volatile uint32_t s_reset_word;

static volatile bool s_active;
static volatile bool s_latch_pending;
static volatile uint32_t s_done_cycles;
static volatile uint32_t *s_active_bsrr;
static bool s_inited;

static void prv_stream_stop(DMA_Stream_TypeDef *stream, uint32_t flags)
{
    DMA_Cmd(stream, DISABLE);
    while ((stream->CR & DMA_SxCR_EN) != 0U) {
        ;
    }
    DMA_ClearFlag(stream, flags);
}

static void prv_stream_config(DMA_Stream_TypeDef *stream,
                              volatile uint32_t *bsrr,
                              const volatile uint32_t *mem,
                              uint16_t count,
                              bool mem_inc)
{
    DMA_InitTypeDef dma;

    DMA_StructInit(&dma);
    dma.DMA_Channel = WS2812_DMA_CHANNEL;
    dma.DMA_PeripheralBaseAddr = (uint32_t)bsrr;
    dma.DMA_Memory0BaseAddr = (uint32_t)mem;
    dma.DMA_DIR = DMA_DIR_MemoryToPeripheral;
    dma.DMA_BufferSize = count;
    dma.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc = mem_inc ? DMA_MemoryInc_Enable : DMA_MemoryInc_Disable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Word;
    dma.DMA_MemoryDataSize = DMA_MemoryDataSize_Word;
    dma.DMA_Mode = DMA_Mode_Normal;
    dma.DMA_Priority = DMA_Priority_VeryHigh;   /* 边沿时刻由 DMA 响应决定，需高于 ADC/串口 */
    dma.DMA_FIFOMode = DMA_FIFOMode_Disable;
    dma.DMA_FIFOThreshold = DMA_FIFOThreshold_Full;
    dma.DMA_MemoryBurst = DMA_MemoryBurst_Single;
    dma.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
    DMA_Init(stream, &dma);
}

/* 发送结束（或出错）的统一收尾，调用方需保证与中断互斥 */
static void prv_finish(void)
{
    TIM_Cmd(WS2812_TIM, DISABLE);
    TIM_DMACmd(WS2812_TIM, WS2812_TIM_DMA_SRC, DISABLE);
    DMA_ITConfig(WS2812_STREAM_RESET, DMA_IT_TC | DMA_IT_TE, DISABLE);

    prv_stream_stop(WS2812_STREAM_SET, WS2812_FLAGS_SET);
    prv_stream_stop(WS2812_STREAM_DATA, WS2812_FLAGS_DATA);
    prv_stream_stop(WS2812_STREAM_RESET, WS2812_FLAGS_RESET);

    if (s_active_bsrr != NULL) {
        *s_active_bsrr = s_reset_word;   /* 确保线路停在低电平，开始复位间隔 */
    }

    s_done_cycles = DWT->CYCCNT;
    s_latch_pending = true;
    s_active = false;
}

bool bsp_ws2812_init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef tim_base;
    TIM_OCInitTypeDef tim_oc;
    NVIC_InitTypeDef nvic;
    uint8_t i;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM8, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE);

    for (i = 0U; i < BSP_WS2812_LANE_MAX; i++) {
        const ws2812_lane_hw_t *hw = &s_lane_hw[i];

        RCC_AHB1PeriphClockCmd(hw->gpio_rcc, ENABLE);
        hw->port->BSRR = (uint32_t)hw->pin << 16;   /* 先输出低，再切成输出模式 */

        gpio.GPIO_Pin = hw->pin;
        gpio.GPIO_Mode = GPIO_Mode_OUT;
        gpio.GPIO_OType = GPIO_OType_PP;
        gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
        gpio.GPIO_Speed = GPIO_Speed_50MHz;
        GPIO_Init(hw->port, &gpio);
    }

    /* TIM8 只产生比较事件触发 DMA，不连接任何输出引脚，也不需要打开 MOE */
    TIM_DeInit(WS2812_TIM);
    tim_base.TIM_Prescaler = 0U;
    tim_base.TIM_Period = WS2812_TIM_ARR;
    tim_base.TIM_CounterMode = TIM_CounterMode_Up;
    tim_base.TIM_ClockDivision = TIM_CKD_DIV1;
    tim_base.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(WS2812_TIM, &tim_base);

    TIM_OCStructInit(&tim_oc);
    tim_oc.TIM_OCMode = TIM_OCMode_Timing;
    tim_oc.TIM_OutputState = TIM_OutputState_Disable;
    tim_oc.TIM_Pulse = WS2812_CCR_SET;
    TIM_OC1Init(WS2812_TIM, &tim_oc);
    tim_oc.TIM_Pulse = WS2812_CCR_T0H;
    TIM_OC2Init(WS2812_TIM, &tim_oc);
    tim_oc.TIM_Pulse = WS2812_CCR_T1H;
    TIM_OC3Init(WS2812_TIM, &tim_oc);
    TIM_DMACmd(WS2812_TIM, WS2812_TIM_DMA_SRC, DISABLE);

    DMA_DeInit(WS2812_STREAM_SET);
    DMA_DeInit(WS2812_STREAM_DATA);
    DMA_DeInit(WS2812_STREAM_RESET);

    nvic.NVIC_IRQChannel = WS2812_DMA_IRQN;
    nvic.NVIC_IRQChannelPreemptionPriority = WS2812_DMA_IRQ_PRIO;
    nvic.NVIC_IRQChannelSubPriority = 0U;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    s_active = false;
    s_latch_pending = false;
    s_active_bsrr = NULL;
    s_inited = true;
    return true;
}

uint32_t *bsp_ws2812_encode_byte(bsp_ws2812_lane_t lane, uint32_t *dst, uint8_t value)
{
    uint32_t bit0_word;
    uint8_t mask;

    if ((lane >= BSP_WS2812_LANE_MAX) || (dst == NULL)) {
        return dst;
    }

    /* 数据字在 T0H 时刻写入：bit 为 0 写复位位(提前拉低)，bit 为 1 写 0(保持高到 T1H) */
    bit0_word = (uint32_t)s_lane_hw[lane].pin << 16;
    for (mask = 0x80U; mask != 0U; mask >>= 1U) {
        *dst++ = ((value & mask) != 0U) ? 0U : bit0_word;
    }

    return dst;
}

bool bsp_ws2812_start(bsp_ws2812_lane_t lane, const uint32_t *words, uint16_t word_count)
{
    const ws2812_lane_hw_t *hw;

    if (!s_inited || (lane >= BSP_WS2812_LANE_MAX) || (words == NULL) || (word_count == 0U)) {
        return false;
    }

    bsp_ws2812_poll();
    if (bsp_ws2812_is_busy()) {
        return false;
    }

    hw = &s_lane_hw[lane];
    s_set_word = hw->pin;
    s_reset_word = (uint32_t)hw->pin << 16;
    s_active_bsrr = &hw->port->BSRR;

    TIM_Cmd(WS2812_TIM, DISABLE);
    TIM_DMACmd(WS2812_TIM, WS2812_TIM_DMA_SRC, DISABLE);
    WS2812_TIM->CNT = 0U;
    WS2812_TIM->SR = 0U;

    prv_stream_stop(WS2812_STREAM_SET, WS2812_FLAGS_SET);
    prv_stream_stop(WS2812_STREAM_DATA, WS2812_FLAGS_DATA);
    prv_stream_stop(WS2812_STREAM_RESET, WS2812_FLAGS_RESET);

    prv_stream_config(WS2812_STREAM_SET, s_active_bsrr, &s_set_word, word_count, false);
    prv_stream_config(WS2812_STREAM_DATA, s_active_bsrr, words, word_count, true);
    prv_stream_config(WS2812_STREAM_RESET, s_active_bsrr, &s_reset_word, word_count, false);
    DMA_ITConfig(WS2812_STREAM_RESET, DMA_IT_TC | DMA_IT_TE, ENABLE);

    DMA_Cmd(WS2812_STREAM_SET, ENABLE);
    DMA_Cmd(WS2812_STREAM_DATA, ENABLE);
    DMA_Cmd(WS2812_STREAM_RESET, ENABLE);

    s_latch_pending = false;
    s_active = true;

    TIM_DMACmd(WS2812_TIM, WS2812_TIM_DMA_SRC, ENABLE);
    TIM_Cmd(WS2812_TIM, ENABLE);
    return true;
}

bool bsp_ws2812_is_busy(void)
{
    if (s_active) {
        return true;
    }

    if (s_latch_pending) {
        uint32_t reset_cycles = BSP_WS2812_RESET_US * (SystemCoreClock / 1000000U);

        if ((uint32_t)(DWT->CYCCNT - s_done_cycles) < reset_cycles) {
            return true;
        }
        s_latch_pending = false;
    }

    return false;
}

void bsp_ws2812_poll(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    if (s_active &&
        ((DMA_GetFlagStatus(WS2812_STREAM_RESET, DMA_FLAG_TCIF4) != RESET) ||
         (DMA_GetFlagStatus(WS2812_STREAM_RESET, DMA_FLAG_TEIF4) != RESET))) {
        prv_finish();
    }
    if (primask == 0U) {
        __enable_irq();
    }
}

void bsp_ws2812_abort(void)
{
    uint32_t primask = __get_PRIMASK();
    uint8_t i;

    __disable_irq();
    if (s_active) {
        prv_finish();
    }
    for (i = 0U; i < BSP_WS2812_LANE_MAX; i++) {
        s_lane_hw[i].port->BSRR = (uint32_t)s_lane_hw[i].pin << 16;
    }
    if (primask == 0U) {
        __enable_irq();
    }
}

void bsp_ws2812_irq_handler(void)
{
    if ((DMA_GetITStatus(WS2812_STREAM_RESET, DMA_IT_TCIF4) != RESET) ||
        (DMA_GetITStatus(WS2812_STREAM_RESET, DMA_IT_TEIF4) != RESET)) {
        if (s_active) {
            prv_finish();
        } else {
            DMA_ClearFlag(WS2812_STREAM_RESET, WS2812_FLAGS_RESET);
        }
    }
}
