#pragma once
#include "driver/ledc.h"
#include "esp_err.h"

#define cont_PWM_FREQ_HZ 50
#define cont_PWM_RES_BITS LEDC_TIMER_16_BIT

typedef struct {
    gpio_num_t gpio_num;    /**< PWM output pin               */
    ledc_channel_t channel; /**< One of LEDC_CHANNEL_0-7      */
    ledc_timer_t timer;     /**< One of LEDC_TIMER_0-3        */
} cont_servo_config_t;

typedef struct cont_servo_t *cont_servo_handle_t;

/* Allocate + initialise one servo */
esp_err_t cont_servo_init(const cont_servo_config_t *cfg, cont_servo_handle_t *out);

/* Set continuous motor direction to clock-wise */
esp_err_t cont_servo_set_CW(cont_servo_handle_t servo);

/* Set continuous motor direction to counter clock-wise */
esp_err_t cont_servo_set_CCW(cont_servo_handle_t servo);

/* Set continuous motor direction to stop */
esp_err_t cont_servo_set_stop(cont_servo_handle_t servo);

/* Set continuous motor speed with proportional control (-1.0 to 1.0) */
esp_err_t cont_servo_set_speed(cont_servo_handle_t servo, float speed);
