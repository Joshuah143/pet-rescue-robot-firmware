#include "arm_control.h"
#include "esp_log.h"
#include "freertos/task.h"
#include <math.h>
#include <string.h>
#include <stdnoreturn.h>

#define L1mm 197
#define L2mm 145


static const char *TAG = "arm_control";
static arm_control_config_t *arm_control_config;

noreturn static void arm_control_task(void *pvParameters) {
    ESP_LOGI(TAG, "Arm control task started");

    while (1) {
        TickType_t last_wake_time = xTaskGetTickCount();

        float target_horizontal_angle = 0.0f;
        float target_height = 0.0f;
        float target_claw_extension = 0.0f;
        float target_claw_grab = 0.0f;

        if (xSemaphoreTake(arm_control_config->config_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            target_horizontal_angle = arm_control_config->target.rotation_target;
            target_height = arm_control_config->target.vertical_target;
            target_claw_extension = arm_control_config->target.claw_target_extension;
            target_claw_grab = arm_control_config->target.claw_target_opening;

            xSemaphoreGive(arm_control_config->config_mutex);
        }

        // Horizontal arm control
        float current_horizontal_angle = 0.0f;
        esp_err_t ret = pot_get_angle_degrees(arm_control_config->pot, &current_horizontal_angle);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "Failed to read potentiometer: %s", esp_err_to_name(ret));
        }

        const float horizontal_error = target_horizontal_angle - current_horizontal_angle;
        // Proportional control with deadband
        float servo_speed;
        const float abs_hor_error = fabsf(horizontal_error);

        if (abs_hor_error <= arm_control_config->rotational_deadband) {
            // Within deadband - stop
            servo_speed = 0.0f;
        } else if (abs_hor_error < 10.0f) { // proportional
            const float normalized_error = (abs_hor_error - arm_control_config->rotational_deadband) / (10.0f - arm_control_config->rotational_deadband);
            const float speed_magnitude = 0.2f + (0.8f * normalized_error); // 0.2 to 1.0
            servo_speed = (horizontal_error > 0) ? speed_magnitude : -speed_magnitude;
        } else {
            servo_speed = (horizontal_error > 0) ? 1.0f : -1.0f;
        }

        cont_servo_set_speed(*arm_control_config->servo, -servo_speed);

        float vertical_motor_speed = 0.0f; // Reset vertical motor speed for next iteration

        // Vertical control
        if (arm_control_config->homed) {
            float vertical_motor_duty = 0.0f;

            // Get target values under mutex protection
            if (xSemaphoreTake(arm_control_config->config_mutex, portMAX_DELAY) == pdTRUE) {
                vertical_motor_duty = arm_control_config->vertical_duty_cycle;
                target_height = arm_control_config->target.vertical_target;
                xSemaphoreGive(arm_control_config->config_mutex);
            }

            const float current_height = (float) encoder_get_position(arm_control_config->encoder);

            if (current_height < 0) {
                vertical_motor_speed = vertical_motor_duty; // move up to avoid negative position
            } else {
                const float height_error = target_height - current_height;

                if (fabsf(height_error) <= arm_control_config->vertical_deadband) {
                    vertical_motor_speed = 0.0f;
                } else {
                    if (height_error > 0) {
                        vertical_motor_speed = vertical_motor_duty;
                    } else {
                        vertical_motor_speed = -vertical_motor_duty;
                    }
                }
            }

            const esp_err_t esp_err = single_h_bridge_set_speed(arm_control_config->h_bridge, -vertical_motor_speed);
            if (esp_err != ESP_OK) {
                ESP_LOGE(TAG, "Failed to set h_bridge speed: %s", esp_err_to_name(esp_err));
            }
        }

        if (gpio_get_level(arm_control_config->limit_switch_pin) == 1) {
            arm_control_config->homed = true;
            arm_control_config->encoder->position = 0; // Reset position on home
            ESP_LOGW(TAG, "Vertical arm homed successfully");
        }

        // Claw servos
        mg90s_set_angle(arm_control_config->grab_servo, target_claw_grab);
        mg90s_set_angle(arm_control_config->extension_servo, target_claw_extension);

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(arm_control_config->sample_period_ms));
    }
}

esp_err_t arm_control_init(arm_control_config_t *config) {
    if (config == NULL) {
        ESP_LOGE(TAG, "Config is NULL");
        return ESP_ERR_INVALID_ARG;
    }

    if (config->config_mutex == NULL) {
        ESP_LOGE(TAG, "Target mutex is NULL");
        return ESP_ERR_INVALID_ARG;
    }

    if (config->sample_period_ms == 0) {
        ESP_LOGE(TAG, "Sample period is 0");
        return ESP_ERR_INVALID_ARG;
    }

    if (config->servo == NULL || config->pot == NULL ||
        config->encoder == NULL || config->h_bridge == NULL ||
        config->grab_servo == NULL || config->extension_servo == NULL) {
        ESP_LOGE(TAG, "Control components are NULL");
        return ESP_ERR_INVALID_ARG;
    }

    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << config->limit_switch_pin),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE // GPIO_INTR_POSEDGE
    };

    esp_err_t ret = gpio_config(&io_conf);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure GPIO pins: %s", esp_err_to_name(ret));
        return ret;
    }

    // Install ISR handler for both pins
    // ret = gpio_install_isr_service(0);
    // if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
    //     // ESP_ERR_INVALID_STATE means ISR service is already installed, which is OK
    //     ESP_LOGE(TAG, "Failed to install ISR service: %s", esp_err_to_name(ret));
    //     vSemaphoreDelete(handle->mutex);
    //     return ret;
    // }
    // ret = gpio_isr_handler_add(config->pin_a, encoder_isr_handler, handle);
    // if (ret != ESP_OK) {
    //     ESP_LOGE(TAG, "Failed to add ISR handler for pin A: %s", esp_err_to_name(ret));
    //     vSemaphoreDelete(handle->mutex);
    //     return ret;
    // }

    arm_control_config = config;

    xTaskCreate(
        arm_control_task,
        "arm_control",
        4096,
        NULL,
        5,
        NULL);

    return ESP_OK;
}

esp_err_t set_arm_angle(const float target_angle_degrees) {
    if (arm_control_config == NULL) {
        ESP_LOGE(TAG, "Arm control not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    if (target_angle_degrees < -130.0f || target_angle_degrees > 100.0f) {
        return ESP_ERR_INVALID_ARG;
    }
    
    if (xSemaphoreTake(arm_control_config->config_mutex, portMAX_DELAY) == pdTRUE) {
        arm_control_config->target.rotation_target = target_angle_degrees;
        xSemaphoreGive(arm_control_config->config_mutex);
        return ESP_OK;
    }
    
    return ESP_FAIL;
}

esp_err_t set_arm_height(const float target_vertical) {
    if (arm_control_config == NULL) {
        ESP_LOGE(TAG, "Arm control not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    if (target_vertical < 0.0f || target_vertical > 7500.0f) {
        return ESP_ERR_INVALID_ARG;
    }
    
    if (xSemaphoreTake(arm_control_config->config_mutex, portMAX_DELAY) == pdTRUE) {
        arm_control_config->target.vertical_target = target_vertical;
        xSemaphoreGive(arm_control_config->config_mutex);
        return ESP_OK;
    }
    
    return ESP_FAIL;
}

esp_err_t set_claw_grab(const float target_angle_degrees) {
    if (arm_control_config == NULL) {
        ESP_LOGE(TAG, "Arm control not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    if (target_angle_degrees < 0.0f || target_angle_degrees > 180.0f) {
        return ESP_ERR_INVALID_ARG;
    }
    
    if (xSemaphoreTake(arm_control_config->config_mutex, portMAX_DELAY) == pdTRUE) {
        arm_control_config->target.claw_target_opening = target_angle_degrees;
        xSemaphoreGive(arm_control_config->config_mutex);
        return mg90s_set_angle(arm_control_config->grab_servo, target_angle_degrees);;
    }
    
    return ESP_FAIL;
}

esp_err_t set_claw_extension(const float target_extension_degrees) {
    if (arm_control_config == NULL) {
        ESP_LOGE(TAG, "Arm control not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    if (target_extension_degrees < 0.0f || target_extension_degrees > 180.0f) {
        return ESP_ERR_INVALID_ARG;
    }
    
    if (xSemaphoreTake(arm_control_config->config_mutex, portMAX_DELAY) == pdTRUE) {
        arm_control_config->target.claw_target_extension = target_extension_degrees;
        xSemaphoreGive(arm_control_config->config_mutex);
        return mg90s_set_angle(arm_control_config->extension_servo, target_extension_degrees);;
    }

    return ESP_FAIL;
}

esp_err_t arm_control_home_vertical(void) {
    if (arm_control_config == NULL) {
        ESP_LOGE(TAG, "Arm control not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    if (arm_control_config->encoder == NULL || arm_control_config->h_bridge == NULL) {
        ESP_LOGE(TAG, "Vertical control components not available");
        return ESP_ERR_NOT_SUPPORTED;
    }

    ESP_LOGI(TAG, "Starting vertical homing sequence");
    arm_control_config->homed = false;

    set_arm_angle(60.0f); // Set arm to a safe horizontal position
    vTaskDelay(pdMS_TO_TICKS(2000)); // Allow time for arm to move
    set_claw_grab(0.0f); // Set claw to a safe opening position
    set_claw_extension(85.0f); // Set claw extension to a minimum
    vTaskDelay(pdMS_TO_TICKS(200)); // Allow time for arm to extend
    
    // Move down slowly until limit switch is triggered
    const uint32_t start_time = xTaskGetTickCount();
    
    while (gpio_get_level(arm_control_config->limit_switch_pin) == 0) {

        const float homing_speed = 1.0f;
        const uint32_t timeout_ms = 10000;

        // Check for timeout
        if ((xTaskGetTickCount() - start_time) > pdMS_TO_TICKS(timeout_ms)) {
            ESP_LOGE(TAG, "Homing timeout - limit switch not reached");
            single_h_bridge_set_speed(arm_control_config->h_bridge, 0.0f);
            return ESP_ERR_TIMEOUT;
        }
        
        // Move down at homing speed
        single_h_bridge_set_speed(arm_control_config->h_bridge, homing_speed);
        vTaskDelay(pdMS_TO_TICKS(10)); // Small delay for control loop
    }
    
    single_h_bridge_set_speed(arm_control_config->h_bridge, 0.0f);

    arm_control_config->homed = true;
    arm_control_config->encoder->position = 0; // Reset position on home

    // stow the arm!
    set_arm_height(5000.0f);
    vTaskDelay(pdMS_TO_TICKS(7000)); // Allow time for arm to move
    set_arm_angle(0.0f); // Set arm to vertical position
    set_claw_extension(0.0f); // Ensure claw is fully retracted
    set_claw_grab(0.0f); // Ensure claw is closed
    vTaskDelay(pdMS_TO_TICKS(5000)); // Allow time for final adjustments
    
    ESP_LOGI(TAG, "Vertical homing completed successfully");
    return ESP_OK;
}

esp_err_t arm_control_get_status(float *current_angle_degrees, float *target_angle_degrees,
                                float *current_height, float *target_height,
                                float *claw_grab_angle, float *claw_extension_angle) {
    if (arm_control_config == NULL) {
        ESP_LOGE(TAG, "Arm control not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    if (current_angle_degrees == NULL || target_angle_degrees == NULL ||
        current_height == NULL || target_height == NULL ||
        claw_grab_angle == NULL || claw_extension_angle == NULL) {
        ESP_LOGE(TAG, "Null pointer provided for output parameters");
        return ESP_ERR_INVALID_ARG;
    }

    // Read current angle from potentiometer
    esp_err_t ret = pot_get_angle_degrees(arm_control_config->pot, current_angle_degrees);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read potentiometer: %s", esp_err_to_name(ret));
        return ret;
    }

    // Read current height from encoder
    *current_height = (float)encoder_get_position(arm_control_config->encoder);

    // Read target values with mutex protection
    if (xSemaphoreTake(arm_control_config->config_mutex, portMAX_DELAY) == pdTRUE) {
        *target_angle_degrees = arm_control_config->target.rotation_target;
        *target_height = arm_control_config->target.vertical_target;
        *claw_grab_angle = arm_control_config->target.claw_target_opening;
        *claw_extension_angle = arm_control_config->target.claw_target_extension;
        xSemaphoreGive(arm_control_config->config_mutex);
        return ESP_OK;
    }

    ESP_LOGE(TAG, "Failed to acquire mutex");
    return ESP_FAIL;
}