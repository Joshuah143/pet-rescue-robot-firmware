#pragma once
#include "driver/ledc.h"

typedef struct {
    gpio_num_t gpio_out;
    gpio_num_t gpio_in;
} ultrasonic_cfg_t;

typedef struct {
    ultrasonic_cfg_t cfg;
    float dist;
} ultrasonic_handle_t;

/**
 * Initialize and instance of an ultrasonic sensor.
 * PARAM: Specific configs of an ultrasonic sensor; cfg, & pass and instance of an uninitialized
 * handle; h.
 */
esp_err_t ultrasonic_init(ultrasonic_cfg_t *cfg, ultrasonic_handle_t *h);

/**
 * Get distance reading from an instance of an ultrasonic sensor.
 * PARAM: Initialized instance of handle.
 * RETURN: distance in cm.
 */
float ultrasonic_get_dist(ultrasonic_handle_t *h);