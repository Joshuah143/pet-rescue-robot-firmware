#ifndef ENCODER_H
#define ENCODER_H

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <stdint.h>

typedef struct {
    gpio_num_t pin_a;
    gpio_num_t pin_b;
    int16_t counts_per_rotation;
} encoder_config_t;

typedef enum { a_high_b_low, a_low_b_high, a_low_b_low, a_high_b_high } encoder_state_t;

typedef struct {
    encoder_config_t config;
    bool initialized;
    encoder_state_t last_state;
    SemaphoreHandle_t mutex;
    volatile uint32_t interrupt_count;     // Counter for debugging
    volatile int32_t position;             // Current position in counts
    volatile uint32_t invalid_transitions; // Count of rejected transitions (noise)
} encoder_handle_t;

esp_err_t encoder_init(encoder_handle_t *handle, const encoder_config_t *config);
uint32_t encoder_get_interrupt_count(encoder_handle_t *handle);
encoder_state_t encoder_get_state(encoder_handle_t *handle);
int32_t encoder_get_position(encoder_handle_t *handle);
int32_t encoder_get_position_degrees(encoder_handle_t *handle);
esp_err_t encoder_reset_position(encoder_handle_t *handle);

#endif // ENCODER_H