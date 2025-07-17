#include "arm_control.h"
#include "esp_log.h"
#include "freertos/task.h"
#include <string.h>
#include <math.h>

static const char *TAG = "arm_control";

static arm_control_params_t arm_params;
static arm_control_target_t arm_target;
static TaskHandle_t arm_control_task_handle = NULL;

#define HYSTERESIS_DEGREES 2.0f

static void arm_control_task(void *pvParameters) {
    arm_control_params_t *params = (arm_control_params_t *)pvParameters;
    TickType_t last_wake_time = xTaskGetTickCount();
    
    typedef enum {
        SERVO_STOPPED,
        SERVO_CW,
        SERVO_CCW
    } servo_state_t;
    
    servo_state_t current_state = SERVO_STOPPED;
    
    ESP_LOGI(TAG, "Arm control task started");
    
    while (1) {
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
            if ((now - last_log_time) >= pdMS_TO_TICKS(1000)) {  // Log every 1 second
                ESP_LOGI(TAG, "Current angle: %.1f, Target angle: %.1f", current_angle, target_angle);
                last_log_time = now;
            }
            
            float error = target_angle - current_angle;
            
            // Apply hysteresis based on current state
            switch (current_state) {
                case SERVO_STOPPED:
                    // Need larger error to start moving
                    if (error > params->target->deadband + HYSTERESIS_DEGREES) {
                        cont_servo_set_CW(*params->servo);
                        current_state = SERVO_CW;
                    } else if (error < -(params->target->deadband + HYSTERESIS_DEGREES)) {
                        cont_servo_set_CCW(*params->servo);
                        current_state = SERVO_CCW;
                    }
                    break;
                    
                case SERVO_CW:
                    // Stop only when error is small enough
                    if (error < params->target->deadband - HYSTERESIS_DEGREES) {
                        cont_servo_set_stop(*params->servo);
                        current_state = SERVO_STOPPED;
                    } else if (error < -params->target->deadband) {
                        // Reverse direction if we've overshot significantly
                        cont_servo_set_CCW(*params->servo);
                        current_state = SERVO_CCW;
                    }
                    break;
                    
                case SERVO_CCW:
                    // Stop only when error is small enough
                    if (error > -(params->target->deadband - HYSTERESIS_DEGREES)) {
                        cont_servo_set_stop(*params->servo);
                        current_state = SERVO_STOPPED;
                    } else if (error > params->target->deadband) {
                        // Reverse direction if we've overshot significantly
                        cont_servo_set_CW(*params->servo);
                        current_state = SERVO_CW;
                    }
                    break;
            }
        }
        
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(params->sample_period_ms));
    }
}

esp_err_t arm_control_init(
    cont_servo_handle_t *servo,
    pot_handle_t *pot,
    arm_control_target_t *initial_target,
    uint32_t sample_period_ms
) {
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
    
    BaseType_t ret = xTaskCreatePinnedToCore(
        arm_control_task,
        "arm_control",
        4096,
        &arm_params,
        tskIDLE_PRIORITY + 3,
        &arm_control_task_handle,
        1
    );
    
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
            ESP_LOGI(TAG, "Target angle updated from %.1f to %.1f", old_target, target_angle_degrees);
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