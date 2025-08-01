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

    // Configure LEDC timer
    ledc_timer_config_t ledc_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = config->timer,
        .duty_resolution = LEDC_TIMER_10_BIT,  // 10-bit resolution (0-1023)
        .freq_hz = config->frequency,
        .clk_cfg = LEDC_AUTO_CLK
    };
    esp_err_t ret = ledc_timer_config(&ledc_timer);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure LEDC timer: %s", esp_err_to_name(ret));
        return ret;
    }

    // Configure LEDC channel
    ledc_channel_config_t ledc_channel = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = config->channel,
        .timer_sel = config->timer,
        .intr_type = LEDC_INTR_DISABLE,
        .gpio_num = config->gpio_num,
        .duty = 0,  // Start with shooter off
        .hpoint = 0
    };
    ret = ledc_channel_config(&ledc_channel);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure LEDC channel: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "Shooter initialized on GPIO %d with %d%% duty cycle", 
             config->gpio_num, config->duty_cycle_percent);
    
    return ESP_OK;
}

esp_err_t shooter_on(shooter_handle_t *handle) {
    if (!handle) {
        return ESP_ERR_INVALID_ARG;
    }

    // Calculate duty value from percentage (10-bit resolution: 0-1023)
    const uint32_t duty = (handle->config.duty_cycle_percent * 1023) / 100;
    
    esp_err_t ret = ledc_set_duty(LEDC_LOW_SPEED_MODE, handle->config.channel, duty);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set duty: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = ledc_update_duty(LEDC_LOW_SPEED_MODE, handle->config.channel);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update duty: %s", esp_err_to_name(ret));
        return ret;
    }

    handle->is_on = true;

    return ESP_OK;
}

esp_err_t shooter_off(shooter_handle_t *handle) {
    if (!handle) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret = ledc_set_duty(LEDC_LOW_SPEED_MODE, handle->config.channel, 0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set duty to 0: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = ledc_update_duty(LEDC_LOW_SPEED_MODE, handle->config.channel);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update duty: %s", esp_err_to_name(ret));
        return ret;
    }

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

    // Stop LEDC channel
    esp_err_t ret = ledc_stop(LEDC_LOW_SPEED_MODE, handle->config.channel, 0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to stop LEDC channel: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "Shooter deinitialized");
    return ESP_OK;
}