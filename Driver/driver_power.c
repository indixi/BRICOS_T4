#include "driver_power.h"
#include "bsp_adc.h"

/* STM32F407: 12-bit ADC, VREF+ 接标称 3.3 V 的 VDDA。 */
static float adc_pin_voltage(bsp_adc_ch_t channel)
{
    return (float)bsp_adc_read_raw(channel) * (3.3f / 4096.0f);
}

bool Driver_Power_Init(void)
{
    // ADC 硬件 (ADC1 扫描 + DMA) 由 bsp_adc_init_default() 在 main 硬件初始化阶段统一完成，
    // 本驱动只负责电压/电流的读取与换算
    return true;
}

float Driver_Power_GetVoltage(void)
{
    // R20 = 100 kΩ, R19 = 10 kΩ: VBAT = Vadc × (R20 + R19) / R19。
    return adc_pin_voltage(BSP_ADC_VOLTAGE) * 11.0f;
}

float Driver_Power_GetCurrent(void)
{
    // R1 = 2 mΩ, INA138 跨导 200 µA/V, R23 = 100 kΩ: ISUM_ADC 为 40 mV/A。
    return adc_pin_voltage(BSP_ADC_CURRENT) / 0.040f;
}
