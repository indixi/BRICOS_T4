#ifndef SYS_DEPTH_CONTROL_H
#define SYS_DEPTH_CONTROL_H

#include "sys_data_pool.h"

#ifndef DEPTH_SAMPLE_TIMEOUT_MS
#define DEPTH_SAMPLE_TIMEOUT_MS 200u
#endif
#ifndef DEPTH_D_FILTER_TAU_S
#define DEPTH_D_FILTER_TAU_S 0.10f
#endif
#define DEPTH_CONTROL_MIN_TARGET_M 0.20f

/* 调试时启用逐新样本日志；平时关闭，避免占用实时通信带宽。 */
#ifndef DEPTH_CONTROL_TRACE_ENABLE
#define DEPTH_CONTROL_TRACE_ENABLE 0
#endif

typedef enum {
    DEPTH_CONTROL_DISABLED,
    DEPTH_CONTROL_ACTIVE,
    DEPTH_CONTROL_FAULT
} depth_control_status_t;

typedef struct {
    bool initialized;
    uint32_t sequence, generation, sample_tick;
    float depth_m, velocity_mps, dt_s;
    float p_term, i_term, d_term, output;
    depth_control_status_t status;
} depth_controller_t;

void Depth_Controller_Reset(depth_controller_t *control, PID_Controller_t *pid);
float Depth_Controller_Update(depth_controller_t *control, PID_Controller_t *pid,
                              const bot_body_state_t *sample, float target_m,
                              float max_depth_m, uint32_t now_tick, uint32_t tick_hz);

#endif
