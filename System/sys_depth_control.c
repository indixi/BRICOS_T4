#include "sys_depth_control.h"
#include <math.h>
#include <string.h>

static float clamp(float value, float limit)
{
    if (limit <= 0.0f) return value;
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

void Depth_Controller_Reset(depth_controller_t *control, PID_Controller_t *pid)
{
    memset(control, 0, sizeof(*control));
    pid->error_int = 0.0f;
    pid->error_last = 0.0f;
}

float Depth_Controller_Update(depth_controller_t *control, PID_Controller_t *pid,
                              const bot_body_state_t *sample, float target_m,
                              float max_depth_m, uint32_t now_tick, uint32_t tick_hz)
{
    const uint32_t timeout_ticks = (uint32_t)(((uint64_t)tick_hz * DEPTH_SAMPLE_TIMEOUT_MS) / 1000u);
    if (!isfinite(target_m) || !isfinite(max_depth_m) || max_depth_m <= 0.0f ||
        !isfinite(pid->kp) || !isfinite(pid->ki) || !isfinite(pid->kd) ||
        !isfinite(pid->integral_max) || !isfinite(pid->output_max) || timeout_ticks == 0u) {
        goto fault;
    }
    if (target_m < 0.0f) target_m = 0.0f;
    if (target_m > max_depth_m) target_m = max_depth_m;
    if (target_m < DEPTH_CONTROL_MIN_TARGET_M) {
        Depth_Controller_Reset(control, pid);
        return 0.0f;
    }
    if (!sample->depth_valid || !isfinite(sample->depth_m) ||
        (uint32_t)(now_tick - sample->depth_sample_tick) >= timeout_ticks) {
        goto fault;
    }

    if (control->initialized && sample->depth_generation != control->generation) {
        Depth_Controller_Reset(control, pid);
    }
    /* 重复读同一个样本时，保持输出，不积分，也不把 D 项置零。 */
    if (control->initialized && sample->depth_sequence == control->sequence) {
        return control->output;
    }

    uint32_t elapsed = (uint32_t)(sample->depth_sample_tick - control->sample_tick);
    if (control->initialized && elapsed >= timeout_ticks) {
        Depth_Controller_Reset(control, pid);
    }
    if (control->initialized && elapsed == 0u) return control->output;

    float error = target_m - sample->depth_m;
    if (control->initialized) {
        control->dt_s = (float)elapsed / (float)tick_hz;
        float velocity = (sample->depth_m - control->depth_m) / control->dt_s;
        float alpha = control->dt_s / (DEPTH_D_FILTER_TAU_S + control->dt_s);
        control->velocity_mps += alpha * (velocity - control->velocity_mps);
    }
    /* 首拍 dt、速度和积分均为零：只输出 P，不产生启动微分冲击。 */
    control->p_term = pid->kp * error;
    control->d_term = -pid->kd * control->velocity_mps;
    float integral = clamp(pid->error_int + error * control->dt_s, pid->integral_max);
    float proposed = control->p_term + pid->ki * integral + control->d_term;
    /* 在深度 PID 自身限幅处阻止积分继续推向饱和，允许反向解饱和。 */
    if (!(pid->output_max > 0.0f &&
          ((proposed > pid->output_max && pid->ki * error > 0.0f) ||
           (proposed < -pid->output_max && pid->ki * error < 0.0f)))) {
        pid->error_int = integral;
    }
    control->i_term = pid->ki * pid->error_int;
    control->output = clamp(control->p_term + control->i_term + control->d_term, pid->output_max);
    if (!isfinite(control->output)) goto fault;
    pid->error_last = error;
    control->depth_m = sample->depth_m;
    control->sample_tick = sample->depth_sample_tick;
    control->sequence = sample->depth_sequence;
    control->generation = sample->depth_generation;
    control->initialized = true;
    control->status = DEPTH_CONTROL_ACTIVE;
    return control->output;

fault:
    Depth_Controller_Reset(control, pid);
    control->status = DEPTH_CONTROL_FAULT;
    return 0.0f;
}
