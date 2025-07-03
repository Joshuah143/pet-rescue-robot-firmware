#pragma once

typedef struct
{
    float Kp, Ki, Kd;       // Gains for each term
    float error;            // Current error = setpoint - input
    float derivative;       // Change in input
    float integral;         // Accumulated error
    float prev_input;       // Last input
    float out_min, out_max; // Clamp bounds for output
} PID;

typedef struct
{
    const float Kp;
    const float Ki;
    const float Kd;
    const float out_min;
    const float out_max;
} PID_Config;

void pid_init(PID *pid, const PID_Config *pid_config);

float pid_compute(PID *pid, float setpoint, float input);

void pid_reset(PID *pid);