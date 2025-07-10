#pragma once
#include "driver/ledc.h"
#include "esp_err.h"

#define MG90S_PWM_FREQ_HZ    50
#define MG90S_PWM_RES_BITS   LEDC_TIMER_16_BIT

typedef struct {
    gpio_num_t     gpio_num;            /**< PWM output pin               */
    ledc_channel_t channel;             /**< One of LEDC_CHANNEL_0-7      */
    ledc_timer_t   timer;               /**< One of LEDC_TIMER_0-3        */
    uint16_t       min_us;              /**< µs pulse at 0°  (≈ 500-600)  */
    uint16_t       max_us;              /**< µs pulse at max° (≈ 2400)    */
    uint16_t       max_deg;             /**< Mechanical travel (typically 180) */
} mg90s_servo_config_t;

typedef struct mg90s_servo_t *mg90s_handle_t;

/* Allocate + initialise one servo */
esp_err_t mg90s_create(const mg90s_servo_config_t *cfg, mg90s_handle_t *out);

/* Move by logical angle (0 … max_deg) */
esp_err_t mg90s_set_angle(mg90s_handle_t servo, float deg);

/* Direct pulse-width control for advanced use-cases */
esp_err_t mg90s_set_pulse_us(mg90s_handle_t servo, uint16_t us);


