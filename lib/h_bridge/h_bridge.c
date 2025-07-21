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

    esp_err_t ret = ledc_timer_config(&ledc_timer);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure LEDC timer: %s", esp_err_to_name(ret));
        return ret;
    }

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
    /* initialize last commanded speeds */
    handle->last_left_speed = 0.0f;
    handle->last_right_speed = 0.0f;
    return ESP_OK;
}

/**
 * @brief Set motor control parameters with differential steering
 *
 * This function sets the speed and direction of the robot using differential steering.
 *
 * @param handle Pointer to the H-bridge handle
 * @param speed Speed value (-1.0 to 1.0), where 0 is stopped, negative values reverse,
 *              and positive values move forward
 * @param direction Turn direction (-2.0 to 2.0), where negative values turn left,
 *                  positive values turn right, and 0 goes straight
 * @return esp_err_t ESP_OK on success, error code on failure
 */
esp_err_t set_motor_control(h_bridge_handle_t *handle, float speed, float direction) {
    if (handle == NULL || !handle->initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    // Standard differential steering algorithm
    // Left motor = speed + direction
    // Right motor = speed - direction
    // This assumes motors are mounted in the same orientation

    float left_motor_speed = speed + (direction * 0.5f); // Scale direction effect
    float right_motor_speed = speed - (direction * 0.5f);

    // Clamp values to valid range [-1.0, 1.0]
    left_motor_speed = fmaxf(-1.0f, fminf(1.0f, left_motor_speed));
    right_motor_speed = fmaxf(-1.0f, fminf(1.0f, right_motor_speed));

    // If motors are on opposite sides of the robot (facing opposite directions),
    // uncomment the following line to invert one motor:
    // right_motor_speed = -right_motor_speed;

    ESP_LOGD(TAG, "Motor control - Speed: %.2f, Direction: %.2f -> Left: %.2f, Right: %.2f", speed,
        direction, left_motor_speed, right_motor_speed);

    // Compensate for rise time
    if (handle->config.pwm_rise_time > 0.0f) {
        float rise_compensation = handle->config.pwm_rise_time * handle->config.motor_pwm_freq;
        if (left_motor_speed > 0.0f) {
            left_motor_speed = fminf(1.0f, left_motor_speed + rise_compensation);
        } else if (left_motor_speed < 0.0f) {
            left_motor_speed = fmaxf(-1.0f, left_motor_speed - rise_compensation);
        }
        if (right_motor_speed > 0.0f) {
            right_motor_speed = fminf(1.0f, right_motor_speed + rise_compensation);
        } else if (right_motor_speed < 0.0f) {
            right_motor_speed = fmaxf(-1.0f, right_motor_speed - rise_compensation);
        }
    }

    // Take mutex for thread-safe LEDC operations
    if (xSemaphoreTake(handle->mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        ESP_LOGI(TAG, "Failed to take mutex for motor");
        return ESP_ERR_TIMEOUT;
    }
    /* Record the last commanded speeds */
    handle->last_left_speed = left_motor_speed;
    handle->last_right_speed = right_motor_speed;

// Motor mapping configuration
// By default: Motor A = Left, Motor B = Right
// If your robot turns the wrong way, swap these assignments:
#define LEFT_MOTOR_FWD handle->config.motor_a_fwd_pwm_channel
#define LEFT_MOTOR_REV handle->config.motor_a_rev_pwm_channel
#define RIGHT_MOTOR_FWD handle->config.motor_b_fwd_pwm_channel
#define RIGHT_MOTOR_REV handle->config.motor_b_rev_pwm_channel

    // Set left motor
    if (left_motor_speed > 0.0f) {
        // Left motor forward
        ledc_set_duty(
            handle->config.ledc_speed_mode, LEFT_MOTOR_FWD, (uint32_t)(left_motor_speed * 1023));
        ledc_set_duty(handle->config.ledc_speed_mode, LEFT_MOTOR_REV, 0);
    } else if (left_motor_speed < 0.0f) {
        // Left motor reverse
        ledc_set_duty(handle->config.ledc_speed_mode, LEFT_MOTOR_FWD, 0);
        ledc_set_duty(
            handle->config.ledc_speed_mode, LEFT_MOTOR_REV, (uint32_t)(-left_motor_speed * 1023));
    } else {
        // Stop left motor
        ledc_set_duty(handle->config.ledc_speed_mode, LEFT_MOTOR_FWD, 0);
        ledc_set_duty(handle->config.ledc_speed_mode, LEFT_MOTOR_REV, 0);
    }

    // Set right motor
    if (right_motor_speed > 0.0f) {
        // Right motor forward
        ledc_set_duty(
            handle->config.ledc_speed_mode, RIGHT_MOTOR_FWD, (uint32_t)(right_motor_speed * 1023));
        ledc_set_duty(handle->config.ledc_speed_mode, RIGHT_MOTOR_REV, 0);
    } else if (right_motor_speed < 0.0f) {
        // Right motor reverse
        ledc_set_duty(handle->config.ledc_speed_mode, RIGHT_MOTOR_FWD, 0);
        ledc_set_duty(
            handle->config.ledc_speed_mode, RIGHT_MOTOR_REV, (uint32_t)(-right_motor_speed * 1023));
    } else {
        // Stop right motor
        ledc_set_duty(handle->config.ledc_speed_mode, RIGHT_MOTOR_FWD, 0);
        ledc_set_duty(handle->config.ledc_speed_mode, RIGHT_MOTOR_REV, 0);
    }

#undef LEFT_MOTOR_FWD
#undef LEFT_MOTOR_REV
#undef RIGHT_MOTOR_FWD
#undef RIGHT_MOTOR_REV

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
/**
 * @brief Get the last commanded motor speeds
 *
 * @param handle Pointer to the H-bridge handle
 * @param left Output pointer to receive last left motor speed
 * @param right Output pointer to receive last right motor speed
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t h_bridge_get_last_speeds(h_bridge_handle_t *handle, float *left, float *right) {
    if (handle == NULL || !handle->initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    /* Protect access with mutex */
    if (xSemaphoreTake(handle->mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    if (left) {
        *left = handle->last_left_speed;
    }
    if (right) {
        *right = handle->last_right_speed;
    }
    xSemaphoreGive(handle->mutex);
    return ESP_OK;
}

/**
 * @brief Control a single motor using the H-bridge
 *
 * This function is designed for controlling a single DC motor where only
 * motor A channels are used. Perfect for vertical lift mechanisms.
 *
 * @param handle Pointer to the H-bridge handle
 * @param speed Motor speed (-1.0 to 1.0)
 *              - Positive values: forward/up motion
 *              - Negative values: reverse/down motion
 *              - 0: stopped
 * @return esp_err_t ESP_OK on success, error code on failure
 */
esp_err_t set_single_motor_control(h_bridge_handle_t *handle, float speed) {
    if (handle == NULL || !handle->initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    // Clamp speed to valid range [-1.0, 1.0]
    speed = fmaxf(-1.0f, fminf(1.0f, speed));

    ESP_LOGD(TAG, "Single motor control - Speed: %.2f", speed);

    // Compensate for rise time
    if (handle->config.pwm_rise_time > 0.0f) {
        float rise_compensation = handle->config.pwm_rise_time * handle->config.motor_pwm_freq;
        if (speed > 0.0f) {
            speed = fminf(1.0f, speed + rise_compensation);
        } else if (speed < 0.0f) {
            speed = fmaxf(-1.0f, speed - rise_compensation);
        }
    }

    // Take mutex for thread-safe LEDC operations
    if (xSemaphoreTake(handle->mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        ESP_LOGI(TAG, "Failed to take mutex for motor");
        return ESP_ERR_TIMEOUT;
    }

    // Set motor A only (using it as the single motor)
    if (speed > 0.0f) {
        // Motor forward
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_a_fwd_pwm_channel,
            (uint32_t)(speed * 1023));
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_a_rev_pwm_channel, 0);
    } else if (speed < 0.0f) {
        // Motor reverse
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_a_fwd_pwm_channel, 0);
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_a_rev_pwm_channel,
            (uint32_t)(-speed * 1023));
    } else {
        // Stop motor
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_a_fwd_pwm_channel, 0);
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_a_rev_pwm_channel, 0);
    }

    // Update the channels
    ledc_update_duty(handle->config.ledc_speed_mode, handle->config.motor_a_fwd_pwm_channel);
    ledc_update_duty(handle->config.ledc_speed_mode, handle->config.motor_a_rev_pwm_channel);

    // Release mutex
    xSemaphoreGive(handle->mutex);
    return ESP_OK;
}

esp_err_t single_h_bridge_init(
    single_h_bridge_handle_t *handle, const single_h_bridge_config_t *config) {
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

    // Configure LEDC timer
    ledc_timer_config_t ledc_timer = {.speed_mode = config->ledc_speed_mode,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = config->ledc_timer_number,
        .freq_hz = config->motor_pwm_freq,
        .clk_cfg = LEDC_AUTO_CLK};

    esp_err_t ret = ledc_timer_config(&ledc_timer);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure LEDC timer: %s", esp_err_to_name(ret));
        vSemaphoreDelete(handle->mutex);
        return ret;
    }

    // Configure forward channel
    ledc_channel_config_t ledc_channel_fwd = {.gpio_num = config->motor_fwd_pwm_pin,
        .speed_mode = config->ledc_speed_mode,
        .channel = config->motor_fwd_pwm_channel,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = config->ledc_timer_number,
        .duty = 0};
    ret = ledc_channel_config(&ledc_channel_fwd);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure forward channel: %s", esp_err_to_name(ret));
        vSemaphoreDelete(handle->mutex);
        return ret;
    }

    // Configure reverse channel
    ledc_channel_config_t ledc_channel_rev = {.gpio_num = config->motor_rev_pwm_pin,
        .speed_mode = config->ledc_speed_mode,
        .channel = config->motor_rev_pwm_channel,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = config->ledc_timer_number,
        .duty = 0};
    ret = ledc_channel_config(&ledc_channel_rev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure reverse channel: %s", esp_err_to_name(ret));
        vSemaphoreDelete(handle->mutex);
        return ret;
    }

    handle->initialized = true;
    handle->last_speed = 0.0f;

    ESP_LOGI(TAG, "Single H-bridge initialized on pins %d (fwd) and %d (rev)",
        config->motor_fwd_pwm_pin, config->motor_rev_pwm_pin);

    return ESP_OK;
}

esp_err_t single_h_bridge_set_speed(single_h_bridge_handle_t *handle, float speed) {
    if (handle == NULL || !handle->initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    // Clamp speed to valid range [-1.0, 1.0]
    speed = fmaxf(-1.0f, fminf(1.0f, speed));

    ESP_LOGD(TAG, "Single motor control - Speed: %.2f", speed);

    // Compensate for rise time
    if (handle->config.pwm_rise_time > 0.0f) {
        float rise_compensation = handle->config.pwm_rise_time * handle->config.motor_pwm_freq;
        if (speed > 0.0f) {
            speed = fminf(1.0f, speed + rise_compensation);
        } else if (speed < 0.0f) {
            speed = fmaxf(-1.0f, speed - rise_compensation);
        }
    }

    // Take mutex for thread-safe LEDC operations
    if (xSemaphoreTake(handle->mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        ESP_LOGE(TAG, "Failed to take mutex");
        return ESP_ERR_TIMEOUT;
    }

    // Record the last commanded speed
    handle->last_speed = speed;

    // Set motor direction and speed
    if (speed > 0.0f) {
        // Forward motion
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_fwd_pwm_channel,
            (uint32_t)(speed * 1023));
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_rev_pwm_channel, 0);
    } else if (speed < 0.0f) {
        // Reverse motion
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_fwd_pwm_channel, 0);
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_rev_pwm_channel,
            (uint32_t)(-speed * 1023));
    } else {
        // Stop motor
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_fwd_pwm_channel, 0);
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_rev_pwm_channel, 0);
    }

    // Update both channels
    ledc_update_duty(handle->config.ledc_speed_mode, handle->config.motor_fwd_pwm_channel);
    ledc_update_duty(handle->config.ledc_speed_mode, handle->config.motor_rev_pwm_channel);

    ESP_LOGD(TAG, "Single motor speed set to %.2f", speed);

    // Release mutex
    xSemaphoreGive(handle->mutex);
    return ESP_OK;
}

esp_err_t single_h_bridge_deinit(single_h_bridge_handle_t *handle) {
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (handle->initialized) {
        if (xSemaphoreTake(handle->mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
            ESP_LOGE(TAG, "Failed to take mutex");
            return ESP_ERR_TIMEOUT;
        }

        // Stop motor before cleanup
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_fwd_pwm_channel, 0);
        ledc_set_duty(handle->config.ledc_speed_mode, handle->config.motor_rev_pwm_channel, 0);
        ledc_update_duty(handle->config.ledc_speed_mode, handle->config.motor_fwd_pwm_channel);
        ledc_update_duty(handle->config.ledc_speed_mode, handle->config.motor_rev_pwm_channel);

        handle->initialized = false;
        xSemaphoreGive(handle->mutex);
    }

    // Delete mutex if it exists
    if (handle->mutex != NULL) {
        vSemaphoreDelete(handle->mutex);
        handle->mutex = NULL;
    }

    ESP_LOGI(TAG, "Single H-bridge deinitialized");
    return ESP_OK;
}
