#include "driver_sht30.h"

#include "bsp_core.h"
#include "bsp_delay.h"
#include "bsp_i2c.h"

#include <stddef.h>

#define SHT30_ADDR                 0x88U     /* 0x44 << 1，ADDR 接 GND */

/* 命令（16 位，MSB 先发） */
#define SHT30_CMD_MEAS_HIGH_NOCS   0x2400U   /* 单次测量，高重复性，不拉伸时钟 */
#define SHT30_CMD_SOFT_RESET       0x30A2U
#define SHT30_CMD_READ_STATUS      0xF32DU
#define SHT30_CMD_CLEAR_STATUS     0x3041U

#define SHT30_SOFT_RESET_MS        2U        /* 手册 tSR 最大 1.5ms */

/* CRC-8：多项式 0x31，初值 0xFF，无反射，无异或输出 */
static uint8_t prv_crc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0xFFU;
    uint8_t i;
    uint8_t bit;

    for (i = 0U; i < len; i++) {
        crc ^= data[i];
        for (bit = 0U; bit < 8U; bit++) {
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x31U) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static sht30_status_t prv_send_cmd(uint16_t cmd)
{
    uint8_t buf[2];

    buf[0] = (uint8_t)(cmd >> 8);
    buf[1] = (uint8_t)(cmd & 0xFFU);
    return bsp_i2c_write(BSP_I2C_SHT30, SHT30_ADDR, buf, 2U) ? SHT30_OK : SHT30_ERR_NACK;
}

/* 读 n 个“2 字节数据 + 1 字节 CRC”字，校验后输出 */
static sht30_status_t prv_read_words(uint16_t *words, uint8_t word_count)
{
    uint8_t buf[6];
    uint8_t i;

    if ((words == NULL) || (word_count == 0U) || (word_count > 2U)) {
        return SHT30_ERR_PARAM;
    }

    if (!bsp_i2c_read(BSP_I2C_SHT30, SHT30_ADDR, buf, (uint16_t)(word_count * 3U))) {
        return SHT30_ERR_NACK;
    }

    for (i = 0U; i < word_count; i++) {
        const uint8_t *w = &buf[i * 3U];

        if (prv_crc8(w, 2U) != w[2]) {
            return SHT30_ERR_CRC;
        }
        words[i] = (uint16_t)(((uint16_t)w[0] << 8) | w[1]);
    }
    return SHT30_OK;
}

bool Driver_SHT30_Init(void)
{
    bsp_i2c_bus_t bus = BSP_I2C_SHT30;
    uint16_t status;

    if (!bsp_i2c_init(&bus, 1U)) {
        return false;
    }

    if (prv_send_cmd(SHT30_CMD_SOFT_RESET) != SHT30_OK) {
        return false;
    }
    bsp_delay_ms(SHT30_SOFT_RESET_MS);

    (void)prv_send_cmd(SHT30_CMD_CLEAR_STATUS);

    /* 读状态寄存器并通过 CRC，才认为器件真正在线 */
    return Driver_SHT30_ReadStatus(&status) == SHT30_OK;
}

sht30_status_t Driver_SHT30_StartMeasure(void)
{
    return prv_send_cmd(SHT30_CMD_MEAS_HIGH_NOCS);
}

sht30_status_t Driver_SHT30_ReadMeasure(float *temp_c, float *humi_rh)
{
    uint16_t raw[2];
    sht30_status_t st = prv_read_words(raw, 2U);

    if (st != SHT30_OK) {
        return st;
    }

    /* 手册换算：T = -45 + 175 * St / 65535，RH = 100 * Srh / 65535 */
    if (temp_c != NULL) {
        *temp_c = -45.0f + 175.0f * ((float)raw[0] / 65535.0f);
    }
    if (humi_rh != NULL) {
        *humi_rh = 100.0f * ((float)raw[1] / 65535.0f);
    }
    return SHT30_OK;
}

sht30_status_t Driver_SHT30_ReadStatus(uint16_t *status)
{
    sht30_status_t st;

    if (status == NULL) {
        return SHT30_ERR_PARAM;
    }

    st = prv_send_cmd(SHT30_CMD_READ_STATUS);
    if (st != SHT30_OK) {
        return st;
    }
    return prv_read_words(status, 1U);
}

const char *Driver_SHT30_StatusString(sht30_status_t st)
{
    switch (st) {
    case SHT30_OK:       return "OK";
    case SHT30_ERR_NACK: return "NACK";
    case SHT30_ERR_CRC:  return "CRC";
    case SHT30_ERR_PARAM:return "PARAM";
    default:             return "UNKNOWN";
    }
}
