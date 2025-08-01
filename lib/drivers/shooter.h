#ifndef SHOOTER_H
#define SHOOTER_H

#include "esp_err.h"
#include "driver/ledc.h"

typedef struct {
    gpio_num_t gpio_num;
    ledc_channel_t channel;
    ledc_timer_t timer;
    uint32_t frequency;
    uint8_t duty_cycle_percent;  // 0-100%
} shooter_config_t;

typedef struct {
    shooter_config_t config;
    bool is_on;
} shooter_handle_t;

esp_err_t shooter_init(const shooter_config_t *config, shooter_handle_t *handle);
esp_err_t shooter_on(shooter_handle_t *handle);
esp_err_t shooter_off(shooter_handle_t *handle);
bool shooter_is_on(const shooter_handle_t *handle);
esp_err_t shooter_deinit(shooter_handle_t *handle);

#endif /* SHOOTER_H */