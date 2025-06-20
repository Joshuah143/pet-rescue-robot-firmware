#include "h_bridge.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>

static const char *TAG = "h_bridge";

esp_err_t h_bridge_init(h_bridge_handle_t *handle, const dual_h_bridge_config_t *config) {
    if (handle == NULL || config == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    // Copy config to handle
    handle->config = *config;
    handle->initialized = false;

    // Create mutex for thread-safe LEDC operations
    handle->mutex = xSemaphoreCreateMutex();
    if (handle->mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return ESP_ERR_NO_MEM;
    }

    ledc_timer_config_t ledc_timer = {.speed_mode = config->ledc_speed_mode,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = config->ledc_timer_number,
        .freq_hz = config->motor_pwm_freq,
        .clk_cfg = LEDC_AUTO_CLK};
    
    esp_err_t timer_ret = ledc_timer_config(&ledc_timer);

    ledc_channel_config_t ledc_channel_a_fwd = {.gpio_num = config->motor_a_fwd_pwm_pin,
        .speed_mode = config->ledc_speed_mode,
        .channel = config->motor_a_fwd_pwm_channel,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = config->ledc_timer_number,
        .duty = 0};
    ledc_channel_config(&ledc_channel_a_fwd);

    ledc_channel_config_t ledc_channel_a_rev = {.gpio_num = config->motor_a_rev_pwm_pin,
        .speed_mode = config->ledc_speed_mode,
        .channel = config->motor_a_rev_pwm_channel,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = config->ledc_timer_number,
        .duty = 0};
    ledc_channel_config(&ledc_channel_a_rev);

    ledc_channel_config_t ledc_channel_b_fwd = {.gpio_num = config->motor_b_fwd_pwm_pin,
        .speed_mode = config->ledc_speed_mode,
        .channel = config->motor_b_fwd_pwm_channel,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = config->ledc_timer_number,
        .duty = 0};
    ledc_channel_config(&ledc_channel_b_fwd);

    ledc_channel_config_t ledc_channel_b_rev = {.gpio_num = config->motor_b_rev_pwm_pin,
        .speed_mode = config->ledc_speed_mode,
        .channel = config->motor_b_rev_pwm_channel,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = config->ledc_timer_number,
        .duty = 0};
    ledc_channel_config(&ledc_channel_b_rev);

    handle->initialized = true;
    return ESP_OK;
}

/**
 * @brief Set motor control parameters
 *
 * This function sets the speed and direction of the motor.
 *
 * @param handle Pointer to the H-bridge handle
 * @param speed Speed value (-128 to 127), where 0 is stopped, negative values reverse, and positive
 * values move forward
 * @param direction Differential speed, 0, is both motors at same speed, higher values turn more,
 * negative is to the right, positive is the left
 * @return esp_err_t ESP_OK on success, error code on failure
 */
esp_err_t set_motor_control(h_bridge_handle_t *handle, float speed, float direction) {
    if (handle == NULL || !handle->initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    // apply differential speed, the real duty cycle only starts after the rise time in a cycle, so
    // we must compensate
    float magnitude = speed; // Speed is already 0.0 - 1.0 range
    float left_direction = magnitude;
    float right_direction = magnitude;

    if (direction < 0.0f) {
        // Turn right
        left_direction -= direction; // Reduce right motor speed
    } else if (direction > 0.0f) {
        // Turn left
        right_direction -= direction; // Reduce left motor speed
    }

    // compensate for rise time
    if (handle->config.pwm_rise_time > 0.0f) {
        float rise_compensation = handle->config.pwm_rise_time * handle->config.motor_pwm_freq;
        if (left_direction > 0.0f) {
            left_direction = fminf(1.0f, left_direction + rise_compensation);
        } else {
            left_direction = fmaxf(-1.0f, left_direction - rise_compensation);
        }
        if (right_direction > 0.0f) {
            right_direction = fminf(1.0f, right_direction + rise_compensation);
        } else {
            right_direction = fmaxf(-1.0f, right_direction - rise_compensation);
        }
    }

    // Take mutex for thread-safe LEDC operations
    if (xSemaphoreTake(handle->mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        ESP_LOGI(TAG, "Failed to take mutex for motor");
        return ESP_ERR_TIMEOUT;
    }

    // TODO: Do we need to set 0s before a new cycle to prevent bad things
    if (left_direction > 0.0f) {
        // Set left motor forward
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_a_fwd_pwm_channel,
            (uint32_t)(left_direction * 1023));
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_a_rev_pwm_channel, 0);
    } else if (left_direction < 0.0f) {
        // Set left motor reverse
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_a_fwd_pwm_channel, 0);
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_a_rev_pwm_channel,
            (uint32_t)(-left_direction * 1023));
    } else {
        // Stop left motor
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_a_fwd_pwm_channel, 0);
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_a_rev_pwm_channel, 0);
    }

    if (right_direction > 0.0f) {
        // Set right motor forward
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_b_fwd_pwm_channel,
            (uint32_t)(right_direction * 1023));
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_b_rev_pwm_channel, 0);
    } else if (right_direction < 0.0f) {
        // Set right motor reverse
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_b_fwd_pwm_channel, 0);
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_b_rev_pwm_channel,
            (uint32_t)(-right_direction * 1023));
    } else {
        // Stop right motor
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_b_fwd_pwm_channel, 0);
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_b_rev_pwm_channel, 0);
    }

    // Update both channels
    ledc_update_duty(handle->config.ledc_speed_mode, handle->config.motor_a_fwd_pwm_channel);
    ledc_update_duty(handle->config.ledc_speed_mode, handle->config.motor_a_rev_pwm_channel);
    ledc_update_duty(handle->config.ledc_speed_mode, handle->config.motor_b_fwd_pwm_channel);
    ledc_update_duty(handle->config.ledc_speed_mode, handle->config.motor_b_rev_pwm_channel);

    // Release mutex
    xSemaphoreGive(handle->mutex);
    return ESP_OK;
}

esp_err_t h_bridge_deinit(h_bridge_handle_t *handle) {
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    
    if (handle->initialized) {

        if (xSemaphoreTake(handle->mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
            ESP_LOGI(TAG, "Failed to take mutex for motor");
            return ESP_ERR_TIMEOUT;
        }

        // Stop all motor outputs before cleanup
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_a_fwd_pwm_channel, 0);
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_a_rev_pwm_channel, 0);
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_b_fwd_pwm_channel, 0);
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_b_rev_pwm_channel, 0);

        
        ledc_update_duty(handle->config.ledc_speed_mode, handle->config.motor_a_fwd_pwm_channel);
        ledc_update_duty(handle->config.ledc_speed_mode, handle->config.motor_a_rev_pwm_channel);
        ledc_update_duty(handle->config.ledc_speed_mode, handle->config.motor_b_fwd_pwm_channel);
        ledc_update_duty(handle->config.ledc_speed_mode, handle->config.motor_b_rev_pwm_channel);

        handle->initialized = false;
        xSemaphoreGive(handle->mutex);
    }

    // Delete mutex if it exists
    if (handle->mutex != NULL) {
        vSemaphoreDelete(handle->mutex);
        handle->mutex = NULL;
    }

    ESP_LOGI(TAG, "H-bridge deinitialized");
    return ESP_OK;
}
