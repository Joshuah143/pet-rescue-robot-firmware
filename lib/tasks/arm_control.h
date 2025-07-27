#ifndef ARM_CONTROL_H
#define ARM_CONTROL_H

#include "cont_servos.h"
#include "driver/gpio.h"
#include "encoder.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "../h_bridge/h_bridge.h"
#include "mg90s_servos.h"
#include "pot.h"

typedef struct {
    float vertical_target;
    float rotation_target;
    float claw_target_extension;
    float claw_target_opening;
} targets_t;

typedef struct {
    targets_t target;  // Current control targets
    SemaphoreHandle_t config_mutex;  // Mutex for thread-safe access to targets

    // All
    const uint32_t sample_period_ms;

    // Horizontal
    cont_servo_handle_t *servo;
    pot_handle_t *pot;
    float rotational_deadband;

    // Vertical control components
    encoder_handle_t *encoder;
    single_h_bridge_handle_t * h_bridge;
    gpio_num_t limit_switch_pin;
    bool homed;
    float vertical_deadband;
    float vertical_duty_cycle;  // Duty cycle for upward movement

    // Claw
    mg90s_handle_t *grab_servo;
    mg90s_handle_t *extension_servo;
} arm_control_config_t;

// init
esp_err_t arm_control_init(arm_control_config_t *config);

// set a horizontal target angle
esp_err_t set_arm_angle(float target_angle_degrees); // [-100, 100] degrees for horizontal servo
esp_err_t set_arm_height(float target_vertical); // [0, ~5000]
esp_err_t set_claw_grab(float target_angle_degrees); // [0, 180] degrees for claw servo
esp_err_t set_claw_extension(float target_extension_degrees); // [0, 180] degrees for claw servo

esp_err_t arm_control_home_vertical(void);

// get state
esp_err_t arm_control_get_status(float *current_angle_degrees, float *target_angle_degrees, 
                                float *current_height, float *target_height,
                                float *claw_grab_angle, float *claw_extension_angle);

#endif // ARM_CONTROL_H