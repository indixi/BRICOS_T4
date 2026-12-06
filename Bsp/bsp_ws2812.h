#ifndef __BSP_WS2812_H
#define __BSP_WS2812_H

#include <stdbool.h>
#include <stdint.h>

/*
 * WS2812 波形输出：TIM8 比较事件触发 DMA2，直接写 GPIO 的 BSRR 寄存器。
 *
 * T4 底板上 WS2812 接在 PE5/PE6（TIM9_CH1/CH2），而 STM32F407 的 TIM9 没有 DMA 请求，
 * 无法再用“定时器 PWM + DMA 改写 CCR”的方式产生波形，所以改为 GPIO 直驱：
 *   - TIM8 以 800kHz 计数（1.25us 一个 bit），只用来产生比较事件，不输出到引脚
 *   - 每个 bit 周期内三次 DMA 写 BSRR：
 *       CC1 -> DMA2 Stream2 Ch7：置高（常量）
 *       CC2 -> DMA2 Stream3 Ch7：T0H 时刻，数据为 0 的 bit 在这里拉低（逐 bit 的缓冲区）
 *       CC3 -> DMA2 Stream4 Ch7：T1H 时刻，全部拉低（常量）；该流的传输完成即一帧结束
 *   - 一帧结束后保持低电平 BSP_WS2812_RESET_US 作为复位/锁存间隔，期间仍视为忙
 *
 * 一次只驱动一个 lane（对应一条灯带）。缓冲区由上层持有：每个数据 bit 占一个 uint32_t。
 */

typedef enum {
    BSP_WS2812_LANE_1 = 0,   /* PE5 (TIM9_CH1 网络) -> RN3 -> U27 灯带口 1 */
    BSP_WS2812_LANE_2,       /* PE6 (TIM9_CH2 网络) -> RN3 -> U28 灯带口 2 */
    BSP_WS2812_LANE_MAX
} bsp_ws2812_lane_t;

#define BSP_WS2812_WORDS_PER_BYTE   8U
#define BSP_WS2812_RESET_US         300U   /* 新版 WS2812B 要求 >280us 低电平才锁存 */

bool bsp_ws2812_init(void);

/* 把一个字节（MSB 先发）编码成 8 个 BSRR 数据字，返回写入后的下一个位置 */
uint32_t *bsp_ws2812_encode_byte(bsp_ws2812_lane_t lane, uint32_t *dst, uint8_t value);

/* 启动一帧发送；words 在发送完成前必须保持有效。忙时返回 false */
bool bsp_ws2812_start(bsp_ws2812_lane_t lane, const uint32_t *words, uint16_t word_count);

/* 发送中或处于复位间隔内返回 true */
bool bsp_ws2812_is_busy(void);

/* 查询方式收尾（调度器启动前中断可能被屏蔽时使用） */
void bsp_ws2812_poll(void);

/* 中止发送并把所有 lane 拉低 */
void bsp_ws2812_abort(void);

/* 由 DMA2_Stream4_IRQHandler 调用 */
void bsp_ws2812_irq_handler(void);

#endif /* __BSP_WS2812_H */
