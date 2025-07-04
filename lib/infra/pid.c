#include "pid.h"
#include "esp_log.h"

#define CLAMP(x, min, max) ((x) < (min) ? (min) : ((x) > (max) ? (max) : (x)))

void pid_init(PID *pid, const PID_Config *pid_config)
{
    pid->Kp         = pid_config->Kp;
    pid->Ki         = pid_config->Ki;
    pid->Kd         = pid_config->Kd;
    pid->out_min    = pid_config->out_min;
    pid->out_max    = pid_config->out_max;
    pid->prev_input = 0.0f;
    pid->integral   = 0.0f;
}

float pid_compute(PID *pid, float setpoint, float input)
{
    pid->error      = setpoint - input;
    pid->integral   += pid->error;
    pid->derivative = (input-pid->prev_input);
    pid->prev_input = input;
    float output    = pid->Kp * pid->error + pid->Ki * pid->integral - pid->Kd * pid->derivative;
    output          = CLAMP(output, pid->out_min, pid->out_max);

    ESP_LOGI("pid", "INPUT: %f", input);

    return output;
}

void pid_reset(PID *pid)
{
    pid->prev_input = 0.0f;
    pid->integral   = 0.0f;
}