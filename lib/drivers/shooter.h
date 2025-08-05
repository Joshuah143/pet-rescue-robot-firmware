#ifndef SHOOTER_H
#define SHOOTER_H

#include "esp_err.h"
#include "driver/gpio.h"

typedef struct {
    gpio_num_t gpio_num;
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