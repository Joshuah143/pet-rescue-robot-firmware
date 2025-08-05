#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "h_bridge.h"
#include "pid.h"
#include "irs.h"
#include "drive_system.h"
#include "stdnoreturn.h"
#include "arm_control.h"
#include "sweep.h"

const float SETPOINT = 0.0f;
const float MID = 2600; // some value above ground noise for both sensors


static const char *TAG = "drive_system";

static drive_sys_params_t drive_params;
volatile static line_follow_state_t state;
volatile static on_line_state_t on_line;

TaskHandle_t line_following_task_handle;

/**
 * Task to line follow (ir 1 is left ir 2 is right)
 * 
 * LOGIC: 
 * ON_LINE_STATE: both sensors are reading voltage values that correspond to reading
 * the tape (for now we say above 50% of the max possible reading) and 
 * the diff between the readings is withing the threshold.
 * 
 * LEFT/RIGHT_LINE_STATE: the diff has exceeded a left/right threshold, but tape is still in
 * scope (within left/right off a threshold).
 * Note: off the left / right threshold should never occur?
 */
noreturn static void line_following_task(void *pvParameters) {
    ESP_LOGI(TAG, "Line following task started");
    ESP_LOGE(TAG, "Line following task started (ERROR level for visibility)");

    TickType_t last_wake_time = xTaskGetTickCount();

    // Initialize line following state ON_LINE_STATE -- arbitrary since will always start on the line
    state = LEFT_LINE_STATE;
    on_line = ON_LINE_STATE;

    while (1) {
        // Update magnitude
        float magnitude;
        if (xSemaphoreTake(drive_params.speed_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            magnitude = *drive_params.magnitude;
            xSemaphoreGive(drive_params.speed_mutex);
        } else {
            ESP_LOGE(TAG, "Failed to take speed mutex");
            continue; // Skip this iteration if we can't take the mutex
        }


        // Read line following IR sensors
        ir_sensor_read(&drive_params.ir1);
        ir_sensor_read(&drive_params.ir2);
        const float ir1_mv = ir_sensor_get_mv(&drive_params.ir1);
        const float ir2_mv = ir_sensor_get_mv(&drive_params.ir2);
        const float line_position = ir1_mv - ir2_mv;

        // Compute PID output for direction control
        float direction = pid_compute(drive_params.pid_controller, SETPOINT, line_position);

        // 0) both sensors see floor
        if (ir1_mv <= MID && ir2_mv <= MID) {
            on_line = OFF_LINE_STATE;
            if (state == LEFT_LINE_STATE) { // last saw tape left
                magnitude = *drive_params.off_line_magnitude;
                direction = -*drive_params.return_speed; // spin right
            } else { // last saw tape right
                magnitude = *drive_params.off_line_magnitude;
                direction = *drive_params.return_speed; // spin left
            }
        } else { // at least one sees the line
            on_line = ON_LINE_STATE;
            if (line_position >= 0) {
                state = LEFT_LINE_STATE;
            } else {
                state = RIGHT_LINE_STATE;
            }
        }

        // Update motor control
        set_motor_control(drive_params.motors, magnitude, direction);

        // Wait for next sample period
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(drive_params.sample_period_ms));
    }
}

// Initialize drive system
TaskHandle_t drive_sys_init(drive_sys_params_t *drive_sys_params)
{
    ESP_LOGE(TAG, "DRIVE SYSTEM INIT CALLED - This confirms drive_system.c is compiled and linked!");

    if (!drive_sys_params->pid_controller || !drive_sys_params->motors || !drive_sys_params->magnitude || 
        !drive_sys_params->motor_enable || !drive_sys_params->return_speed || !drive_sys_params->off_line_magnitude){
        ESP_LOGE(TAG, "Invalid parameters provided to drive_system_init");
    }

    // Store parameters
    drive_params.pid_controller = drive_sys_params->pid_controller;
    drive_params.motors = drive_sys_params->motors;
    drive_params.magnitude = drive_sys_params->magnitude;
    drive_params.motor_enable = drive_sys_params->motor_enable;
    drive_params.sample_period_ms = drive_sys_params->sample_period_ms;
    drive_params.ir1 = drive_sys_params->ir1;
    drive_params.ir2 = drive_sys_params->ir2;
    drive_params.left_detection_ir = drive_sys_params->left_detection_ir;
    drive_params.right_detection_ir = drive_sys_params->right_detection_ir;
    drive_params.speed_mutex = xSemaphoreCreateMutex();
    drive_params.return_speed = drive_sys_params->return_speed;
    drive_params.off_line_magnitude = drive_sys_params->off_line_magnitude;

    ESP_LOGI(TAG, "Drive system initialized - Sample period: %lu ms", drive_sys_params->sample_period_ms);

    const BaseType_t ret = xTaskCreate(
        line_following_task,
        "line_follow",
        4096*4,
        NULL,
        5, // Priority
        &line_following_task_handle);

    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create line following task");
    }

    return line_following_task_handle;
}

// Get the current PID controller instance
PID *drive_system_get_pid_controller(void) {
    return drive_params.pid_controller;
}

// Get current motor magnitude value
float drive_system_get_magnitude(void) {
    if (xSemaphoreTake(drive_params.speed_mutex, pdMS_TO_TICKS(100)) == pdTRUE && drive_params.magnitude)
    {
        const float magnitude = *drive_params.magnitude;
        xSemaphoreGive(drive_params.speed_mutex);
        return magnitude;
    }

    return 0.0f;
}

line_follow_state_t get_line_state(void) {
    return state;
}

on_line_state_t get_on_line_state(void) {
    return on_line;
}

void set_drive_speed(const float speed) {
    // Check range [-1, 1]
    if (speed < -1.0f || speed > 1.0f) {
        ESP_LOGE(TAG, "Error: Speed %.2f out of range [-1, 1]", speed);
        return;
    }
    
    // Take semaphore and set speed
    if (xSemaphoreTake(drive_params.speed_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        *drive_params.magnitude = speed;
        xSemaphoreGive(drive_params.speed_mutex);
    } else {
        ESP_LOGE(TAG, "Error setting drive speed - failed to take mutex");
    }
}

void set_line_state(line_follow_state_t s) {
    state = s;
}