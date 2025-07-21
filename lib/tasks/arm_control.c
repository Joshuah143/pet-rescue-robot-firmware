#include "arm_control.h"
#include "esp_log.h"
#include "freertos/task.h"
#include <math.h>
#include <string.h>

static const char *TAG = "arm_control";

static arm_control_params_t arm_params;
static arm_control_target_t arm_target;
static vertical_control_target_t vertical_target;
static TaskHandle_t arm_control_task_handle = NULL;

// Global servo handles
mg90s_handle_t *g_claw_servo_handle = NULL;
mg90s_handle_t *g_extension_servo_handle = NULL;

// Static servo target angles
static float claw_servo_target_angle = 90.0f;      // Default to center position
static float extension_servo_target_angle = 90.0f; // Default to center position
static SemaphoreHandle_t servo_mutex = NULL;

#define HYSTERESIS_DEGREES 2.0f
#define VERTICAL_HYSTERESIS_COUNTS 5

static void arm_control_task(void *pvParameters) {
    arm_control_params_t *params = (arm_control_params_t *)pvParameters;
    TickType_t last_wake_time = xTaskGetTickCount();

    typedef enum { VERTICAL_STOPPED, VERTICAL_UP, VERTICAL_DOWN } vertical_state_t;

    vertical_state_t vertical_state = VERTICAL_STOPPED;

    ESP_LOGI(TAG, "Arm control task started");

    while (1) {
        // Horizontal arm control
        float current_angle = 0.0f;
        float target_angle = 0.0f;

        if (xSemaphoreTake(params->target_mutex, portMAX_DELAY) == pdTRUE) {
            target_angle = params->target->target_angle;
            xSemaphoreGive(params->target_mutex);
        }

        if (params->pot != NULL) {
            esp_err_t ret = pot_get_angle_degrees(params->pot, &current_angle);
            if (ret != ESP_OK) {
                ESP_LOGW(TAG, "Failed to read potentiometer: %s", esp_err_to_name(ret));
                // Continue with control loop even if read fails occasionally
            }
            // Only log angle periodically to reduce spam
            static TickType_t last_log_time = 0;
            TickType_t now = xTaskGetTickCount();
            if ((now - last_log_time) >= pdMS_TO_TICKS(1000)) { // Log every 1 second
                ESP_LOGI(
                    TAG, "Current angle: %.1f, Target angle: %.1f", current_angle, target_angle);
                last_log_time = now;
            }

            float error = target_angle - current_angle;

            // Proportional control with deadband
            float servo_speed = 0.0f;
            float abs_error = fabsf(error);

            if (abs_error <= params->target->deadband) {
                // Within deadband - stop
                servo_speed = 0.0f;
            } else if (abs_error < 10.0f) {
                // Proportional zone (5-10 degrees)
                // Map error from deadband to 10 degrees -> speed from 0.2 to 1.0
                float normalized_error =
                    (abs_error - params->target->deadband) / (10.0f - params->target->deadband);
                float speed_magnitude = 0.2f + (0.8f * normalized_error); // 0.2 to 1.0
                servo_speed = (error > 0) ? speed_magnitude : -speed_magnitude;
            } else {
                // Large error - full speed
                servo_speed = (error > 0) ? 1.0f : -1.0f;
            }

            // Set servo speed
            cont_servo_set_speed(*params->servo, servo_speed);

            // Log only when speed changes significantly
            static float last_logged_speed = 0.0f;
            if (fabsf(servo_speed - last_logged_speed) > 0.1f) {
                ESP_LOGI(TAG, "Servo control - Error: %.1f°, Speed: %.2f", error, servo_speed);
                last_logged_speed = servo_speed;
            }
        }

        // Vertical control
        if (params->vertical_enabled && params->encoder != NULL && params->h_bridge != NULL) {
            float current_height = 0.0f;
            float target_height = 0.0f;
            float up_duty = 0.0f;
            float down_duty = 0.0f;

            // Get target values under mutex protection
            if (xSemaphoreTake(params->target_mutex, portMAX_DELAY) == pdTRUE) {
                target_height = params->vertical_target->target_height;
                up_duty = params->vertical_target->up_duty_cycle;
                down_duty = params->vertical_target->down_duty_cycle;
                xSemaphoreGive(params->target_mutex);
            }

            // Get current height from encoder
            current_height = (float)encoder_get_position(params->encoder);

            // Check limit switch
            bool at_limit = gpio_get_level(params->limit_switch_pin) == 0; // Assuming active low

            float height_error = target_height - current_height;

            // Apply hysteresis based on current state
            switch (vertical_state) {
            case VERTICAL_STOPPED:
                // Need larger error to start moving
                if (height_error > params->vertical_target->deadband + VERTICAL_HYSTERESIS_COUNTS &&
                    !at_limit) {
                    single_h_bridge_set_speed(params->h_bridge, up_duty);
                    vertical_state = VERTICAL_UP;
                } else if (height_error <
                           -(params->vertical_target->deadband + VERTICAL_HYSTERESIS_COUNTS)) {
                    single_h_bridge_set_speed(params->h_bridge, -down_duty);
                    vertical_state = VERTICAL_DOWN;
                }
                break;

            case VERTICAL_UP:
                // Stop if we hit limit switch or error is small enough
                if (at_limit ||
                    height_error < params->vertical_target->deadband - VERTICAL_HYSTERESIS_COUNTS) {
                    single_h_bridge_set_speed(params->h_bridge, 0.0f);
                    vertical_state = VERTICAL_STOPPED;
                } else if (height_error < -params->vertical_target->deadband) {
                    // Reverse direction if we've overshot significantly
                    single_h_bridge_set_speed(params->h_bridge, -down_duty);
                    vertical_state = VERTICAL_DOWN;
                }
                break;

            case VERTICAL_DOWN:
                // Stop only when error is small enough
                if (height_error >
                    -(params->vertical_target->deadband - VERTICAL_HYSTERESIS_COUNTS)) {
                    single_h_bridge_set_speed(params->h_bridge, 0.0f);
                    vertical_state = VERTICAL_STOPPED;
                } else if (height_error > params->vertical_target->deadband && !at_limit) {
                    // Reverse direction if we've overshot significantly
                    single_h_bridge_set_speed(params->h_bridge, up_duty);
                    vertical_state = VERTICAL_UP;
                }
                break;
            }

            // Log vertical position periodically
            static TickType_t last_vertical_log_time = 0;
            TickType_t now = xTaskGetTickCount();
            if ((now - last_vertical_log_time) >= pdMS_TO_TICKS(1000)) {
                ESP_LOGI(TAG, "Vertical - Current: %.1f, Target: %.1f, At limit: %d",
                    current_height, target_height, at_limit);
                last_vertical_log_time = now;
            }
        }

        // MG90S servo control (only in manual mode)
        if (g_claw_servo_handle != NULL && g_extension_servo_handle != NULL) {
            float claw_target = 90.0f, extension_target = 90.0f;

            // Get target angles under mutex protection
            if (servo_mutex != NULL && xSemaphoreTake(servo_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                claw_target = claw_servo_target_angle;
                extension_target = extension_servo_target_angle;
                xSemaphoreGive(servo_mutex);

                // Set servo angles
                mg90s_set_angle(g_claw_servo_handle, claw_target);
                mg90s_set_angle(g_extension_servo_handle, extension_target);
            }
        }

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(params->sample_period_ms));
    }
}

esp_err_t arm_control_init(cont_servo_handle_t *servo, pot_handle_t *pot,
    arm_control_target_t *initial_target, uint32_t sample_period_ms) {
    if (servo == NULL || pot == NULL || initial_target == NULL) {
        ESP_LOGE(TAG, "Invalid parameters");
        return ESP_ERR_INVALID_ARG;
    }

    if (arm_control_task_handle != NULL) {
        ESP_LOGE(TAG, "Arm control already initialized");
        return ESP_ERR_INVALID_STATE;
    }

    arm_params.servo = servo;
    arm_params.pot = pot;
    arm_params.target = &arm_target;
    arm_params.sample_period_ms = sample_period_ms;

    memcpy(&arm_target, initial_target, sizeof(arm_control_target_t));

    arm_params.target_mutex = xSemaphoreCreateMutex();
    if (arm_params.target_mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return ESP_ERR_NO_MEM;
    }

    // Create servo mutex if not already created
    if (servo_mutex == NULL) {
        servo_mutex = xSemaphoreCreateMutex();
        if (servo_mutex == NULL) {
            ESP_LOGE(TAG, "Failed to create servo mutex");
            vSemaphoreDelete(arm_params.target_mutex);
            return ESP_ERR_NO_MEM;
        }
    }

    BaseType_t ret = xTaskCreatePinnedToCore(arm_control_task, "arm_control", 4096, &arm_params,
        tskIDLE_PRIORITY + 3, &arm_control_task_handle, 1);

    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create arm control task");
        vSemaphoreDelete(arm_params.target_mutex);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Arm control initialized with target angle: %.1f, deadband: %.1f",
        initial_target->target_angle, initial_target->deadband);

    return ESP_OK;
}

esp_err_t arm_control_set_target(float target_angle_degrees) {
    if (arm_params.target_mutex == NULL) {
        ESP_LOGE(TAG, "Arm control not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(arm_params.target_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        float old_target = arm_params.target->target_angle;
        arm_params.target->target_angle = target_angle_degrees;
        xSemaphoreGive(arm_params.target_mutex);

        // Only log if the angle actually changed by more than 0.1 degrees
        if (fabs(old_target - target_angle_degrees) > 0.1f) {
            ESP_LOGI(
                TAG, "Target angle updated from %.1f to %.1f", old_target, target_angle_degrees);
        }
        return ESP_OK;
    }

    return ESP_ERR_TIMEOUT;
}

esp_err_t arm_control_get_status(float *current_angle, float *target_angle) {
    if (arm_params.target_mutex == NULL) {
        ESP_LOGE(TAG, "Arm control not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    if (current_angle != NULL && arm_params.pot != NULL) {
        esp_err_t ret = pot_get_angle_degrees(arm_params.pot, current_angle);
        if (ret != ESP_OK) {
            return ret;
        }
    }

    if (xSemaphoreTake(arm_params.target_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (target_angle != NULL) {
            *target_angle = arm_params.target->target_angle;
        }
        xSemaphoreGive(arm_params.target_mutex);
        return ESP_OK;
    }

    return ESP_ERR_TIMEOUT;
}

esp_err_t arm_control_init_vertical(encoder_handle_t *encoder, single_h_bridge_handle_t *h_bridge,
    gpio_num_t limit_switch_pin, vertical_control_target_t *initial_vertical_target) {
    if (encoder == NULL || h_bridge == NULL || initial_vertical_target == NULL) {
        ESP_LOGE(TAG, "Invalid vertical control parameters");
        return ESP_ERR_INVALID_ARG;
    }

    if (arm_control_task_handle == NULL) {
        ESP_LOGE(TAG, "Arm control not initialized. Call arm_control_init first");
        return ESP_ERR_INVALID_STATE;
    }

    // Configure limit switch as input with pull-up
    gpio_config_t io_conf = {.pin_bit_mask = (1ULL << limit_switch_pin),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE};
    esp_err_t ret = gpio_config(&io_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure limit switch GPIO: %s", esp_err_to_name(ret));
        return ret;
    }

    arm_params.encoder = encoder;
    arm_params.h_bridge = h_bridge;
    arm_params.limit_switch_pin = limit_switch_pin;
    arm_params.vertical_target = &vertical_target;

    memcpy(&vertical_target, initial_vertical_target, sizeof(vertical_control_target_t));

    arm_params.vertical_enabled = true;

    ESP_LOGI(TAG, "Vertical control initialized with target height: %.1f, deadband: %.1f",
        initial_vertical_target->target_height, initial_vertical_target->deadband);

    return ESP_OK;
}

esp_err_t arm_control_set_vertical_target(float target_height) {
    if (arm_params.target_mutex == NULL) {
        ESP_LOGE(TAG, "Arm control not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    if (!arm_params.vertical_enabled) {
        ESP_LOGE(TAG, "Vertical control not enabled");
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(arm_params.target_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        float old_target = arm_params.vertical_target->target_height;
        arm_params.vertical_target->target_height = target_height;
        xSemaphoreGive(arm_params.target_mutex);

        if (fabs(old_target - target_height) > 0.1f) {
            ESP_LOGI(TAG, "Vertical target updated from %.1f to %.1f", old_target, target_height);
        }
        return ESP_OK;
    }

    return ESP_ERR_TIMEOUT;
}

esp_err_t arm_control_set_vertical_duty_cycles(float up_duty, float down_duty) {
    if (arm_params.target_mutex == NULL) {
        ESP_LOGE(TAG, "Arm control not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    if (!arm_params.vertical_enabled) {
        ESP_LOGE(TAG, "Vertical control not enabled");
        return ESP_ERR_INVALID_STATE;
    }

    // Clamp duty cycles to valid range
    up_duty = fmaxf(0.0f, fminf(1.0f, up_duty));
    down_duty = fmaxf(0.0f, fminf(1.0f, down_duty));

    if (xSemaphoreTake(arm_params.target_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        arm_params.vertical_target->up_duty_cycle = up_duty;
        arm_params.vertical_target->down_duty_cycle = down_duty;
        xSemaphoreGive(arm_params.target_mutex);

        ESP_LOGI(TAG, "Vertical duty cycles updated - Up: %.2f, Down: %.2f", up_duty, down_duty);
        return ESP_OK;
    }

    return ESP_ERR_TIMEOUT;
}

esp_err_t arm_control_get_vertical_status(float *current_height, float *target_height) {
    if (arm_params.target_mutex == NULL) {
        ESP_LOGE(TAG, "Arm control not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    if (!arm_params.vertical_enabled) {
        ESP_LOGE(TAG, "Vertical control not enabled");
        return ESP_ERR_INVALID_STATE;
    }

    if (current_height != NULL && arm_params.encoder != NULL) {
        *current_height = (float)encoder_get_position(arm_params.encoder);
    }

    if (xSemaphoreTake(arm_params.target_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (target_height != NULL) {
            *target_height = arm_params.vertical_target->target_height;
        }
        xSemaphoreGive(arm_params.target_mutex);
        return ESP_OK;
    }

    return ESP_ERR_TIMEOUT;
}

esp_err_t arm_control_home_vertical(void) {
    if (arm_params.target_mutex == NULL) {
        ESP_LOGE(TAG, "Arm control not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    if (!arm_params.vertical_enabled) {
        ESP_LOGE(TAG, "Vertical control not enabled");
        return ESP_ERR_INVALID_STATE;
    }

    ESP_LOGI(TAG, "Homing vertical axis...");

    // Move down slowly until limit switch is hit
    single_h_bridge_set_speed(arm_params.h_bridge, -0.3f); // Slow downward movement

    // Wait for limit switch
    int timeout_ms = 10000; // 10 second timeout
    int elapsed_ms = 0;
    while (gpio_get_level(arm_params.limit_switch_pin) != 0 && elapsed_ms < timeout_ms) {
        vTaskDelay(pdMS_TO_TICKS(10));
        elapsed_ms += 10;
    }

    // Stop motor
    single_h_bridge_set_speed(arm_params.h_bridge, 0.0f);

    if (elapsed_ms >= timeout_ms) {
        ESP_LOGE(TAG, "Homing timeout - limit switch not reached");
        return ESP_ERR_TIMEOUT;
    }

    // Reset encoder position to 0
    if (arm_params.encoder != NULL) {
        encoder_reset_position(arm_params.encoder);
        // Also set target to 0
        if (xSemaphoreTake(arm_params.target_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            arm_params.vertical_target->target_height = 0.0f;
            xSemaphoreGive(arm_params.target_mutex);
        }
    }

    ESP_LOGI(TAG, "Vertical axis homed successfully");
    return ESP_OK;
}

esp_err_t arm_control_set_claw_servo_angle(float angle) {
    if (servo_mutex == NULL) {
        ESP_LOGE(TAG, "Servo control not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    // Clamp angle to valid range (0-180 degrees)
    angle = fmaxf(0.0f, fminf(180.0f, angle));

    if (xSemaphoreTake(servo_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        claw_servo_target_angle = angle;
        xSemaphoreGive(servo_mutex);
        ESP_LOGI(TAG, "Claw servo target angle set to %.1f", angle);
        return ESP_OK;
    }

    return ESP_ERR_TIMEOUT;
}

esp_err_t arm_control_set_extension_servo_angle(float angle) {
    if (servo_mutex == NULL) {
        ESP_LOGE(TAG, "Servo control not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    // Clamp angle to valid range (0-180 degrees)
    angle = fmaxf(0.0f, fminf(180.0f, angle));

    if (xSemaphoreTake(servo_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        extension_servo_target_angle = angle;
        xSemaphoreGive(servo_mutex);
        ESP_LOGI(TAG, "Extension servo target angle set to %.1f", angle);
        return ESP_OK;
    }

    return ESP_ERR_TIMEOUT;
}

esp_err_t arm_control_get_servo_angles(float *claw_angle, float *extension_angle) {
    if (servo_mutex == NULL) {
        ESP_LOGE(TAG, "Servo control not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(servo_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (claw_angle != NULL) {
            *claw_angle = claw_servo_target_angle;
        }
        if (extension_angle != NULL) {
            *extension_angle = extension_servo_target_angle;
        }
        xSemaphoreGive(servo_mutex);
        return ESP_OK;
    }

    return ESP_ERR_TIMEOUT;
}