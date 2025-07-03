#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "h_bridge.h"
#include "pid.h"

// Type definitions
typedef float (*sensor_input_fn)(void);

// Structure to hold drive system parameters
typedef struct {
    PID* pid_controller;
    sensor_input_fn get_line_position;
    h_bridge_handle_t* motors;
    float* magnitude;
    bool* motor_enable;
    uint32_t sample_period_ms;
} drive_system_params_t;

static const char* TAG = "drive_system";

// Global parameters for the task
static drive_system_params_t drive_params;

// Line following control task
static void line_following_task(void* pvParameters) {
    ESP_LOGI(TAG, "Line following task started");
    
    const float SETPOINT = 0.0f;  // Center of line
    TickType_t last_wake_time = xTaskGetTickCount();
    
    while (1) {
        // Check if motors are enabled
        if (drive_params.motor_enable && *drive_params.motor_enable) {
            // Get current line position from sensor
            float line_position = 0.0f;
            if (drive_params.get_line_position) {
                line_position = drive_params.get_line_position();
            }
            
            // Compute PID output for direction control
            float direction = pid_compute(drive_params.pid_controller, SETPOINT, line_position);
            
            // Get current magnitude (speed)
            float speed = 0.0f;
            if (drive_params.magnitude) {
                speed = *drive_params.magnitude;
            }
            
            // Apply motor control with constant speed and PID-controlled direction
            // Direction output from PID will steer the robot
            // Positive direction = turn right, negative = turn left
            if (drive_params.motors && drive_params.motors->initialized) {
                set_motor_control(drive_params.motors, speed, direction);
            }
            
            ESP_LOGD(TAG, "Line pos: %.3f, PID out: %.3f, Speed: %.3f", 
                     line_position, direction, speed);
        } else {
            // Motors disabled, stop
            if (drive_params.motors && drive_params.motors->initialized) {
                set_motor_control(drive_params.motors, 0.0f, 0.0f);
            }
            
            // Reset PID integral when disabled to prevent windup
            if (drive_params.pid_controller) {
                pid_reset(drive_params.pid_controller);
            }
        }
        
        // Wait for next sample period
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(drive_params.sample_period_ms));
    }
}

// Initialize drive system
esp_err_t drive_system_init(
    PID* pid_controller,
    sensor_input_fn get_line_position,
    h_bridge_handle_t* motors,
    float* magnitude,
    bool* motor_enable,
    uint32_t sample_period_ms
) {
    if (!pid_controller || !motors || !magnitude || !motor_enable) {
        ESP_LOGE(TAG, "Invalid parameters provided to drive_system_init");
        return ESP_ERR_INVALID_ARG;
    }
    
    // Store parameters
    drive_params.pid_controller = pid_controller;
    drive_params.get_line_position = get_line_position;
    drive_params.motors = motors;
    drive_params.magnitude = magnitude;
    drive_params.motor_enable = motor_enable;
    drive_params.sample_period_ms = sample_period_ms;
    
    // Ensure Kd is 0 for PI control only
    pid_controller->Kd = 0.0f;
    
    ESP_LOGI(TAG, "Drive system initialized - Sample period: %lu ms", sample_period_ms);
    ESP_LOGI(TAG, "PID parameters - Kp: %.3f, Ki: %.3f (Kd forced to 0)", 
             pid_controller->Kp, pid_controller->Ki);
    
    // Create line following task
    BaseType_t ret = xTaskCreate(
        line_following_task,
        "line_follow",
        4096,
        NULL,
        5,  // Priority
        NULL
    );
    
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create line following task");
        return ESP_FAIL;
    }
    
    return ESP_OK;
}

// Example sensor input function (to be implemented based on actual hardware)
// This would typically read from line sensors and return:
// Negative values = line is to the left
// Positive values = line is to the right
// 0 = line is centered
float example_line_sensor_input(void) {
    // TODO: Replace with actual sensor reading
    // For now, return 0 (centered)
    return 0.0f;
}
