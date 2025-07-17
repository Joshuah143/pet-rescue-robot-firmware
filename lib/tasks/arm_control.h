#ifndef ARM_CONTROL_H
#define ARM_CONTROL_H

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "cont_servos.h"
#include "pot.h"


typedef struct {
    float target_angle;
    float deadband;
} arm_control_target_t;

typedef struct {
    cont_servo_handle_t *servo;
    pot_handle_t *pot;
    arm_control_target_t *target;
    SemaphoreHandle_t target_mutex;
    uint32_t sample_period_ms;
} arm_control_params_t;

esp_err_t arm_control_init(
    cont_servo_handle_t *servo,
    pot_handle_t *pot,
    arm_control_target_t *initial_target,
    uint32_t sample_period_ms
);

esp_err_t arm_control_set_target(float target_angle_degrees);

esp_err_t arm_control_get_status(float *current_angle, float *target_angle);

#endif // ARM_CONTROL_H