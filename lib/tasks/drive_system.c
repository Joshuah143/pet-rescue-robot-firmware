#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "h_bridge.h"
#include "pid.h"

typedef enum {
    ON_LINE_STATE,
    LEFT_LINE_STATE,
    RIGHT_LINE_STATE,
    LEFT_HOLYFUCK_LINE_STATE,
    RIGHT_HOLYFUCK_LINE_STATE
} line_follow_state_t;

// Line Following Thresholds (tune these experimentally)
const float LEFT_ON_THRESH = 5.0f;
const float RIGHT_ON_THRESH = -5.0f;
const float LEFT_OFF_THRESH = 10.0f;
const float RIGHT_OFF_THRESH = -10.0f;
const float SETPOINT = 0.0f;

// Type definitions
typedef float (*sensor_input_fn)(void);
typedef struct {
    PID *pid_controller;
    sensor_input_fn get_line_position;
    h_bridge_handle_t *motors;
    float *magnitude;
    bool *motor_enable;
    uint32_t sample_period_ms;
} drive_system_params_t;

static const char *TAG = "drive_system";

static drive_system_params_t drive_params;

// TODO: refactor line following -> pass phototransistor voltage values to this 
// function -> if state = left_line && both sensors start reading white values then go to left_HOLYFUCK_line state
static void line_following_task(void *pvParameters) {
    ESP_LOGI(TAG, "Line following task started");

    TickType_t last_wake_time = xTaskGetTickCount();

    while (1) {
        float line_position = drive_params.get_line_position();
        float magnitude = *drive_params.magnitude;
        
        // Compute PID output for direction control
        float direction = pid_compute(drive_params.pid_controller, SETPOINT, line_position);

        line_follow_state_t state;

        if (line_position > RIGHT_ON_THRESH && line_position < LEFT_ON_THRESH)
        {
            state = ON_LINE_STATE;
        }
        else if (line_position >= LEFT_ON_THRESH && line_position < LEFT_OFF_THRESH)
        {
            state = LEFT_LINE_STATE;
            magnitude *= 0.8f; // Small slow down (tune as needed)
        }
        else if (line_position <= RIGHT_ON_THRESH && line_position > RIGHT_OFF_THRESH)
        {
            state = RIGHT_LINE_STATE;
            magnitude *= 0.8f; // Small slow down (tune as needed)
        }
        else if (line_position >= LEFT_OFF_THRESH)
        {
            state = LEFT_HOLYFUCK_LINE_STATE;
            magnitude = 0.0f; // Stop forward motion
        }
        else if (line_position <= RIGHT_OFF_THRESH)
        {
            state = RIGHT_HOLYFUCK_LINE_STATE;
            magnitude = 0.0f; // Stop forward motion
        }
        else
        {
            state = ON_LINE_STATE;
        }

        ESP_LOGI(TAG, "Line position: %f, direction: %f, mag: %f", line_position, direction,
            magnitude);

        set_motor_control(drive_params.motors, magnitude, direction);
        
        // Wait for next sample period
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(drive_params.sample_period_ms));
    }
}

// Initialize drive system
esp_err_t drive_system_init(PID *pid_controller, sensor_input_fn get_line_position,
    h_bridge_handle_t *motors, float *magnitude, bool *motor_enable, uint32_t sample_period_ms) {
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

    BaseType_t ret = xTaskCreate(line_following_task, "line_follow", 4096, NULL,
        5, // Priority
        NULL);

    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create line following task");
        return ESP_FAIL;
    }

    return ESP_OK;
}

// Get the current PID controller instance
PID *drive_system_get_pid_controller(void) {
    return drive_params.pid_controller;
}

// Get current motor magnitude value
float drive_system_get_magnitude(void) {
    if (drive_params.magnitude) {
        return *drive_params.magnitude;
    }
    return 0.0f;
}