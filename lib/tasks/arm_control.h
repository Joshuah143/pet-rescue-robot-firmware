#ifndef ARM_CONTROL_H
#define ARM_CONTROL_H

#include "cont_servos.h"
#include "driver/gpio.h"
#include "encoder.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "h_bridge.h"
#include "mg90s_servos.h"
#include "pot.h"

typedef struct {
    float target_angle;
    float deadband;
} arm_control_target_t;

typedef struct {
    float target_height;   // Target height in encoder counts
    float deadband;        // Deadband for vertical position
    float up_duty_cycle;   // Duty cycle for upward movement (0.0 to 1.0)
    float down_duty_cycle; // Duty cycle for downward movement (0.0 to 1.0)
} vertical_control_target_t;

typedef struct {
    cont_servo_handle_t *servo;
    pot_handle_t *pot;
    arm_control_target_t *target;
    SemaphoreHandle_t target_mutex;
    uint32_t sample_period_ms;

    // Vertical control components
    encoder_handle_t *encoder;
    single_h_bridge_handle_t *h_bridge;
    gpio_num_t limit_switch_pin;
    vertical_control_target_t *vertical_target;
    bool vertical_enabled;
} arm_control_params_t;

esp_err_t arm_control_init(cont_servo_handle_t *servo, pot_handle_t *pot,
    arm_control_target_t *initial_target, uint32_t sample_period_ms);

esp_err_t arm_control_init_vertical(encoder_handle_t *encoder, single_h_bridge_handle_t *h_bridge,
    gpio_num_t limit_switch_pin, vertical_control_target_t *initial_vertical_target);

esp_err_t arm_control_set_target(float target_angle_degrees);

esp_err_t arm_control_set_vertical_target(float target_height);

esp_err_t arm_control_set_vertical_duty_cycles(float up_duty, float down_duty);

esp_err_t arm_control_get_status(float *current_angle, float *target_angle);

esp_err_t arm_control_get_vertical_status(float *current_height, float *target_height);

esp_err_t arm_control_home_vertical(void);

// MG90S servo control functions
esp_err_t arm_control_set_claw_servo_angle(float angle);
esp_err_t arm_control_set_extension_servo_angle(float angle);
esp_err_t arm_control_get_servo_angles(float *claw_angle, float *extension_angle);

// Global servo handles for simple access from arm control task
extern mg90s_handle_t *g_claw_servo_handle;
extern mg90s_handle_t *g_extension_servo_handle;

#endif // ARM_CONTROL_H