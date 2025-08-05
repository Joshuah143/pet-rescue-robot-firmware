#include "shooter.h"
#include "esp_log.h"

static const char *TAG = "shooter";

esp_err_t shooter_init(const shooter_config_t *config, shooter_handle_t *handle) {
    if (!config || !handle) {
        return ESP_ERR_INVALID_ARG;
    }

    // Copy config to handle
    handle->config = *config;
    handle->is_on = false;

    // Configure GPIO as output
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << config->gpio_num),
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE
    };

    const esp_err_t ret = gpio_config(&io_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure GPIO: %s", esp_err_to_name(ret));
        return ret;
    }

    // Start with shooter off
    gpio_set_level(config->gpio_num, 0);

    ESP_LOGI(TAG, "Shooter initialized on GPIO %d", config->gpio_num);
    
    return ESP_OK;
}

esp_err_t shooter_on(shooter_handle_t *handle) {
    if (!handle) {
        return ESP_ERR_INVALID_ARG;
    }

    gpio_set_level(handle->config.gpio_num, 1);
    handle->is_on = true;

    return ESP_OK;
}

esp_err_t shooter_off(shooter_handle_t *handle) {
    if (!handle) {
        return ESP_ERR_INVALID_ARG;
    }

    gpio_set_level(handle->config.gpio_num, 0);
    handle->is_on = false;

    return ESP_OK;
}

bool shooter_is_on(const shooter_handle_t *handle) {
    if (!handle) {
        return false;
    }
    return handle->is_on;
}

esp_err_t shooter_deinit(shooter_handle_t *handle) {
    if (!handle) {
        return ESP_ERR_INVALID_ARG;
    }

    // Turn off first
    shooter_off(handle);

    // Reset GPIO to default state
    gpio_reset_pin(handle->config.gpio_num);

    ESP_LOGI(TAG, "Shooter deinitialized");
    return ESP_OK;
}