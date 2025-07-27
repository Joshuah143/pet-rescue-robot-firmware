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
const float MID = 2100; // some value above ground noise for both sensors
const float RETURN_SPEED = 0.9f; // Speed to return to line if lost

static const char *TAG = "drive_system";

static drive_sys_params_t drive_params;
static line_follow_state_t state;
static uint32_t drive_loop_counter = 0;

TaskHandle_t line_following_task_handle;
TaskHandle_t wall_detect_task_handle;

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
 * 
 * LEFT/RIGHT_HOLYFUCK_LINE_STATE: both sensors read voltage corresponding to not reading
 * tape (for now we say below 50% of max reading) & no other state logic works. left/right dictated by prev state.
 * Note: logic for prev state == ON_LINE_STATE not handled but should never occur.
 */
noreturn static void line_following_task(void *pvParameters)
{
    
    ESP_LOGI(TAG, "Line following task started");
    ESP_LOGE(TAG, "Line following task started (ERROR level for visibility)");

    TickType_t last_wake_time = xTaskGetTickCount();

    // Initialize line following state ON_LINE_STATE
    state = LEFT_LINE_STATE;

    while (1) 
    {
        // If paused wait until notified
        if (ulTaskNotifyTake(pdTRUE, 0) == 0) { // Do line following logic

            // Update magnitude
            float magnitude = *drive_params.magnitude;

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
                if (state == LEFT_LINE_STATE) { // last saw tape left
                    magnitude = 0.0f;
                    direction = -RETURN_SPEED; // spin right
                } else { // last saw tape right
                    magnitude = 0.0f;
                    direction = RETURN_SPEED; // spin left
                }
            } else { // at least one sees the line
                if (line_position >= 0) {
                    state = LEFT_LINE_STATE; // left sensor sees tape
                } else {
                    state = RIGHT_LINE_STATE; // right sensor sees tape
                }
            }
            
            // Update motor control
            set_motor_control(drive_params.motors, magnitude, direction);
        } else { // Paused triggered. wait indefinately until resumed

            // Update motor control
            set_motor_control(drive_params.motors, 0, 0);

            // Pause indefinately or until xTaskNotifyGive(line_following_task_handle); is called.
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY); 
        }

        // Wait for next sample period
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(drive_params.sample_period_ms));
    }
}

typedef enum {
    WAITING_FOR_FIRST_WALL,
    WAITING_FOR_WALL_TO_CLEAR,
    WAITING_FOR_GATE,
    WAITING_FOR_WINDOW,
} wall_state_t;

volatile wall_state_t wall_state = WAITING_FOR_FIRST_WALL;

noreturn static void wall_detect_task(void *pvParameters) {
    while (1) {
        ir_sensor_read(&drive_params.wall_detect_ir);
        bool wall_detected = (ir_sensor_get_mv(&drive_params.wall_detect_ir) < 1500);
        switch (wall_state) {
            case WAITING_FOR_FIRST_WALL:
                if (wall_detected) {
                    wall_state = WAITING_FOR_WALL_TO_CLEAR;
                }
                break;
            case WAITING_FOR_WALL_TO_CLEAR:
                if (!wall_detected) {
                    wall_state = WAITING_FOR_GATE;
                }
                break;
            case WAITING_FOR_GATE:
                if (wall_detected) {
                    wall_state = WAITING_FOR_WINDOW;
                    xTaskNotifyGive(line_following_task_handle); // Pause line follow task
                    TickType_t start1 = xTaskGetTickCount();
                    vTaskDelayUntil(&start1, pdMS_TO_TICKS(1000)); // precise 1-second delay
                    esp_err_t sweeping_ret = sweep_for_pet(&drive_params.right_detection_ir,
                         &drive_params.left_detection_ir, 50, 70, 100, 3); // Only ret when sweeping is complete
                    if (sweeping_ret == ESP_OK) {
                        ESP_LOGI(TAG, "Drive system initialized successfully!");
                    } else {
                        ESP_LOGE(TAG, "Failed to initialize drive system: %s", esp_err_to_name(sweeping_ret));
                    }
                }
                break;
            case WAITING_FOR_WINDOW:
                if (wall_detected) {
                    // Delay until certain it's a wall and not the gate again
                    TickType_t start2 = xTaskGetTickCount();
                    vTaskDelayUntil(&start2, pdMS_TO_TICKS(1000)); // precise 1-second delay

                    // Recheck condition
                    if (ir_sensor_get_mv(&drive_params.wall_detect_ir) < 1500) {
                        xTaskNotifyGive(line_following_task_handle); // Pause line following
                        vTaskSuspend(NULL); // Self-suspend this task
                    }
                }
                break;
            default:
                break;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

// Initialize drive system
esp_err_t drive_sys_init(drive_sys_params_t *drive_sys_params)
{
    ESP_LOGE(TAG, "DRIVE SYSTEM INIT CALLED - This confirms drive_system.c is compiled and linked!");

    if (!drive_sys_params->pid_controller || !drive_sys_params->motors || !drive_sys_params->magnitude || !drive_sys_params->motor_enable){
        ESP_LOGE(TAG, "Invalid parameters provided to drive_system_init");
        return ESP_ERR_INVALID_ARG;
    }

    // Store parameters
    drive_params.pid_controller = drive_sys_params->pid_controller;
    drive_params.motors = drive_sys_params->motors;
    drive_params.magnitude = drive_sys_params->magnitude;
    drive_params.motor_enable = drive_sys_params->motor_enable;
    drive_params.sample_period_ms = drive_sys_params->sample_period_ms;
    drive_params.ir1 = drive_sys_params->ir1;
    drive_params.ir2 = drive_sys_params->ir2;
    drive_params.wall_detect_ir = drive_sys_params->wall_detect_ir;
    drive_params.left_detection_ir = drive_sys_params->left_detection_ir;
    drive_params.right_detection_ir = drive_sys_params->right_detection_ir;

    ESP_LOGI(TAG, "Drive system initialized - Sample period: %lu ms", drive_sys_params->sample_period_ms);

    BaseType_t ret = xTaskCreate(
        line_following_task,
        "line_follow",
        4096*4,
        NULL,
        5, // Priority
        &line_following_task_handle);

    // ret = xTaskCreate(
    //     wall_detect_task,
    //     "wall_detect",
    //     4096*4,
    //     NULL,
    //     5,
    //     &wall_detect_task_handle
    // );

    if (ret != pdPASS) 
    {
        ESP_LOGE(TAG, "Failed to create line following task");
        return ESP_FAIL;
    }

    return ESP_OK;
}

// Get the current PID controller instance
PID *drive_system_get_pid_controller(void) 
{

    return drive_params.pid_controller;
}

// Get current motor magnitude value
float drive_system_get_magnitude(void) 
{

    if (drive_params.magnitude) 
    {
        return *drive_params.magnitude;
    }

    return 0.0f;
}

line_follow_state_t get_line_state(void)
{
    return state;
}

uint32_t get_drive_loop_counter(void)
{
    return drive_loop_counter;
}