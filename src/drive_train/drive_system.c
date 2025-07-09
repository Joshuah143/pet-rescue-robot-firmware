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

        float line_position = drive_params.get_line_position();

        // Compute PID output for direction control
        float direction = pid_compute(drive_params.pid_controller, SETPOINT, line_position);

        ESP_LOGI(TAG, "Line position: %f, direction: %f, mag: %f", line_position, direction, *drive_params.magnitude);

        set_motor_control(drive_params.motors, direction, *drive_params.magnitude);
        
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
    
    ESP_LOGI(TAG, "Drive system initialized - Sample period: %lu ms", sample_period_ms);
    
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

// Get the current PID controller instance
PID* drive_system_get_pid_controller(void) {
    return drive_params.pid_controller;
}

// Get current motor magnitude value
float drive_system_get_magnitude(void) {
    if (drive_params.magnitude) {
        return *drive_params.magnitude;
    }
    return 0.0f;
}