#include "task_sensor.h"
#include "driver_ms5837.h"
#include "sys_data_pool.h"
#include "sys_depth_control.h"
#include "sys_monitor.h"
#include "sys_log.h"
#include <math.h>
#include <string.h>

#define DEPTH_SAMPLE_PERIOD_MS 20u
#define DEPTH_TEMP_EVERY_SAMPLES 20u
#define DEPTH_RETRY_MS 20u

typedef enum { START_TEMP, WAIT_TEMP, WAIT_PRESSURE_SLOT, WAIT_PRESSURE, RETRY } depth_phase_t;
typedef struct {
    depth_phase_t phase;
    TickType_t conversion_tick, pressure_tick, retry_tick;
    uint32_t generation;
    unsigned count;
    bool pressure_started, failed;
    float temperature;
} depth_sampler_t;

static volatile bool s_depth_enabled = true;
static volatile uint32_t s_depth_generation;

void Task_Depth_SetEnabled(bool enabled)
{
    /* 控制任务是唯一调用者。协作暂停，不在 bit-bang I2C 中途挂起任务。 */
    taskENTER_CRITICAL();
    s_depth_enabled = enabled;
    ++s_depth_generation;
    Bot_State_InvalidateDepth();
    taskEXIT_CRITICAL();
}

static bool elapsed(TickType_t now, TickType_t start, uint32_t ms)
{
    return (TickType_t)(now - start) >= pdMS_TO_TICKS(ms);
}

static void sample_failed(depth_sampler_t *sampler)
{
    if (!sampler->failed) {
        Bot_State_InvalidateDepth();
        LOG_ERROR("MS5837 acquisition failed; depth invalid");
    }
    sampler->failed = true;
    sampler->phase = RETRY;
    sampler->retry_tick = xTaskGetTickCount();
    sampler->pressure_started = false;
    sampler->count = 0u;
}

static void depth_sample_step(depth_sampler_t *sampler)
{
    if (sampler->generation != s_depth_generation) {
        memset(sampler, 0, sizeof(*sampler));
        sampler->generation = s_depth_generation;
    }
    if (!s_depth_enabled) return;
    TickType_t now = xTaskGetTickCount();
    if ((sampler->phase == WAIT_TEMP || sampler->phase == WAIT_PRESSURE) &&
        elapsed(now, sampler->conversion_tick, DEPTH_SAMPLE_TIMEOUT_MS)) {
        /* 调度停顿后的旧 ADC 不能用“刚读取”的时间戳伪装成新样本。 */
        sample_failed(sampler);
        return;
    }
    float depth;
    switch (sampler->phase) {
    case START_TEMP:
        if (!Driver_Ms5837_Start_Temp_Conversion()) { sample_failed(sampler); break; }
        sampler->conversion_tick = xTaskGetTickCount(); /* I2C 命令成功完成后计时 */
        sampler->phase = WAIT_TEMP;
        break;
    case WAIT_TEMP:
        /* 多等一 tick，覆盖记录命令完成时间时的 tick 量化误差。 */
        if ((TickType_t)(now - sampler->conversion_tick) < pdMS_TO_TICKS(MS5837_CONVERSION_WAIT_MS) + 1u) break;
        if (!Driver_Ms5837_Read_Temp(&sampler->temperature) || !isfinite(sampler->temperature)) {
            sample_failed(sampler); break;
        }
        sampler->count = 0u;
        sampler->phase = WAIT_PRESSURE_SLOT;
        /* 温度已完成，可在同一轮检查压力启动时间。 */
        /* fall through */
    case WAIT_PRESSURE_SLOT:
        if (sampler->pressure_started && !elapsed(now, sampler->pressure_tick, DEPTH_SAMPLE_PERIOD_MS)) break;
        if (!Driver_Ms5837_Start_Pressure_Conversion()) { sample_failed(sampler); break; }
        sampler->conversion_tick = xTaskGetTickCount();
        sampler->pressure_tick = sampler->conversion_tick;
        sampler->pressure_started = true;
        sampler->phase = WAIT_PRESSURE;
        break;
    case WAIT_PRESSURE:
        if ((TickType_t)(now - sampler->conversion_tick) < pdMS_TO_TICKS(MS5837_CONVERSION_WAIT_MS) + 1u) break;
        if (!Driver_Ms5837_Read_Pressure_Depth(NULL, &depth) || !isfinite(depth)) {
            sample_failed(sampler); break;
        }
        /* 若读取过程中控制任务切换待机，禁止把旧转换结果重新标成有效。 */
        taskENTER_CRITICAL();
        if (s_depth_enabled && sampler->generation == s_depth_generation) {
            /* 以转换完成的保守时刻标记样本，读取延迟不计入测量时间。 */
            Bot_State_Push_DepthTemp(depth, sampler->temperature,
                                    (uint32_t)(sampler->conversion_tick + pdMS_TO_TICKS(MS5837_CONVERSION_WAIT_MS) + 1u));
        }
        taskEXIT_CRITICAL();
        if (sampler->failed) LOG_INFO("MS5837 acquisition recovered");
        sampler->failed = false;
        sampler->phase = (++sampler->count >= DEPTH_TEMP_EVERY_SAMPLES) ? START_TEMP : WAIT_PRESSURE_SLOT;
        break;
    case RETRY:
        if (elapsed(now, sampler->retry_tick, DEPTH_RETRY_MS)) sampler->phase = START_TEMP;
        break;
    }
}

void Task_Depth_Core(void *argument)
{
    (void)argument;
    depth_sampler_t sampler = {0};
    while (1) {
        depth_sample_step(&sampler);
        Bot_Task_CheckIn_Monitor(TASK_ID_MS5837);
        /* 相对延时不会补跑旧调度周期；ADC 读取还单独检查实际已等待的时间。 */
        vTaskDelay(pdMS_TO_TICKS(s_depth_enabled ? 1u : 10u));
    }
}
