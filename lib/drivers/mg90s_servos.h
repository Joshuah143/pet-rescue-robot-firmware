#pragma once
#include "driver/ledc.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include <stdbool.h>

#define MG90S_PWM_FREQ_HZ    50
#define MG90S_PWM_RES_BITS   LEDC_TIMER_16_BIT
#define MG90S_MAX_DUTY (1UL << MG90S_PWM_RES_BITS) - 1 // (2^res)-1
#define MIN_US 2400
#define MAX_US 400
#define MAX_DEG 180
#define CLAW_TRIGGER_PIN GPIO_NUM_15

#define ESP_INTR_FLAG_DEFAULT 0
static QueueHandle_t gpio_evt_queue = NULL; // May not be able to make multiple queues with this...

typedef struct {
    gpio_num_t     gpio_num; // PWM output pin
    gpio_num_t     gpio_trig_num; // gpio trigger pin
    ledc_channel_t channel;  // One of LEDC_CHANNEL_0-7
    ledc_timer_t   timer;    // One of LEDC_TIMER_0-3
} mg90s_config_t;

typedef struct mg90s_servo_t {
    mg90s_config_t cfg;
    uint32_t       position_deg;
} mg90s_handle_t;

/* Initialize a servo */
esp_err_t mg90s_init(const mg90s_config_t *cfg, mg90s_handle_t *out);

/* Move by logical angle */
esp_err_t mg90s_set_angle(mg90s_handle_t *servo, float deg);

/* Direct pulse-width control for advanced use-cases */
esp_err_t mg90s_set_pulse_us(mg90s_handle_t *servo, uint16_t us);


