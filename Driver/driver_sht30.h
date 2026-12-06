#ifndef __DRIVER_SHT30_H
#define __DRIVER_SHT30_H

#include <stdbool.h>
#include <stdint.h>

/*
 * SHT30-DIS 板载温湿度传感器（T4 底板 U29）
 *   - 软件 I2C 总线 BSP_I2C_SHT30：PB8 = SCL，PB9 = SDA，外部 5.1k 上拉
 *   - ADDR 接 GND -> 7 位地址 0x44（8 位写地址 0x88）
 *   - 使用单次测量、高重复性、不拉伸时钟的命令（0x2400）：
 *     软件 I2C 不支持时钟拉伸，测量未完成时传感器对读地址回 NACK
 *
 * 推荐用法（任务中，非阻塞）：
 *     Driver_SHT30_StartMeasure();
 *     vTaskDelay(pdMS_TO_TICKS(SHT30_MEAS_TIME_MS));
 *     Driver_SHT30_ReadMeasure(&temp_c, &humi_rh);
 */

#define SHT30_MEAS_TIME_MS   20U   /* 高重复性测量最长 15.5ms，留余量 */

typedef enum {
    SHT30_OK = 0,
    SHT30_ERR_NACK,      /* 设备无应答（未接、地址错、测量未完成） */
    SHT30_ERR_CRC,       /* 数据 CRC 校验失败 */
    SHT30_ERR_PARAM
} sht30_status_t;

/**
 * @brief  初始化：配置 I2C 引脚、软复位并读一次状态寄存器确认器件在线
 * @note   内含约 2ms 阻塞延时，只在上电初始化时调用一次
 */
bool Driver_SHT30_Init(void);

/** @brief 发起一次单次测量（高重复性，不拉伸时钟） */
sht30_status_t Driver_SHT30_StartMeasure(void);

/**
 * @brief  读取测量结果并换算
 * @param  temp_c  温度（℃），可为 NULL
 * @param  humi_rh 相对湿度（%RH，0~100），可为 NULL
 * @note   必须在 StartMeasure 之后至少 SHT30_MEAS_TIME_MS 再调用
 */
sht30_status_t Driver_SHT30_ReadMeasure(float *temp_c, float *humi_rh);

/** @brief 读取 16 位状态寄存器（含 CRC 校验），用于诊断 */
sht30_status_t Driver_SHT30_ReadStatus(uint16_t *status);

const char *Driver_SHT30_StatusString(sht30_status_t st);

#endif /* __DRIVER_SHT30_H */
