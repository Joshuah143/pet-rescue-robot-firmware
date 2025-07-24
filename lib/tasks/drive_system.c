#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "h_bridge.h"
#include "pid.h"
#include "irs.h"
#include "drive_system.h"

// Internal enum
typedef enum {
    ON_LINE_STATE,
    LEFT_LINE_STATE,
    RIGHT_LINE_STATE,
    LEFT_HOLYFUCK_LINE_STATE,
    RIGHT_HOLYFUCK_LINE_STATE,
    ERROR_STATE
} line_follow_state_t;

// Internal Line Following constants (tune these experimentally)
const float LEFT_ON_THRESH = 5.0f;
const float RIGHT_ON_THRESH = -5.0f;
const float LEFT_OFF_THRESH = 10.0f;
const float RIGHT_OFF_THRESH = -10.0f;
const float SETPOINT = 0.0f;
const float MAX_ADC_READING_MV = 2500.0f;
const float MIN_ADC_READING_MV = 1900.0f;

static const char *TAG = "drive_system";

static drive_sys_params_t drive_params;

/**
 * Task to line follow (ir 1 is left ir 2 is right)
 * 
 * LOGIC: 
 * ON_LINE_STATE: both sensors are reading voltage values that corrispond to reading 
 * the tape (for now we say above 50% of the max possible reading) and 
 * the diff betwwen the readings is withing the threshold.
 * 
 * LEFT/RIGHT_LINE_STATE: the diff has exceeded left/right threshold but tape is still in 
 * scope (within left/right off threshold).
 * Note: off left/right threshold should never occurr?
 * 
 * LEFT/RIGHT_HOLYFUCK_LINE_STATE: both sensors read voltage corrisponding to not reading 
 * tape (for now we say below 50% of max reading) & no other state logic works. left/right dictated by prev state.
 * Note: logic for prev state == ON_LINE_STATE not handled but should never occurr.
 */
static void line_following_task(void *pvParameters)
{
    
    ESP_LOGI(TAG, "Line following task started");

    TickType_t last_wake_time = xTaskGetTickCount();

    // Initialize line following state ON_LINE_STATE
    line_follow_state_t state = ON_LINE_STATE;

    while (1) 
    {
        // Update magnitude
        float magnitude = *drive_params.magnitude;

        // Read line following IR sensors
        ir_sensor_read(&drive_params.ir1);
        ir_sensor_read(&drive_params.ir2);
        float ir1_mv = (float)ir_sensor_get_mv(&drive_params.ir1);
        float ir2_mv = (float)ir_sensor_get_mv(&drive_params.ir2);
        float line_position = ir1_mv - ir2_mv;
        
        // Compute PID output for direction control
        float direction = pid_compute(drive_params.pid_controller, SETPOINT, line_position);

        if (line_position > RIGHT_ON_THRESH && line_position < LEFT_ON_THRESH 
            && ir1_mv > (MAX_ADC_READING_MV + MIN_ADC_READING_MV) / 2.0 && ir2_mv > (MAX_ADC_READING_MV + MIN_ADC_READING_MV) / 2.0)
            && ir1_mv > (MAX_ADC_READING_MV + MIN_ADC_READING_MV) / 2.0 && ir2_mv > (MAX_ADC_READING_MV + MIN_ADC_READING_MV) / 2.0)
        {

            state = ON_LINE_STATE;
        }
        else if (line_position >= LEFT_ON_THRESH && line_position < LEFT_OFF_THRESH)
        {

            state = LEFT_LINE_STATE;
            magnitude *= 0.8f; // Small slow down (tune as needed) NOTE: prob dont need
        }
        else if (line_position <= RIGHT_ON_THRESH && line_position > RIGHT_OFF_THRESH)
        {

            state = RIGHT_LINE_STATE;
            magnitude *= 0.8f; // Small slow down (tune as needed) NOTE: prob not needed
        }
        else if ((state == LEFT_LINE_STATE || state == LEFT_HOLYFUCK_LINE_STATE) 
            && ir1_mv <= MAX_ADC_READING_MV / 2.0 && ir2_mv <= MAX_ADC_READING_MV / 2.0)
        {

            state = LEFT_HOLYFUCK_LINE_STATE;
            magnitude = 0.0f; // Stop forward motion
            direction = -0.7f; // Stop PID control and slowly turn right at a constant rate
        }
        else if ((state == RIGHT_LINE_STATE || state == RIGHT_HOLYFUCK_LINE_STATE) 
            && ir1_mv <= (MAX_ADC_READING_MV + MIN_ADC_READING_MV) / 2.0 && ir2_mv <= (MAX_ADC_READING_MV + MIN_ADC_READING_MV) / 2.0)
            && ir1_mv <= (MAX_ADC_READING_MV + MIN_ADC_READING_MV) / 2.0 && ir2_mv <= (MAX_ADC_READING_MV + MIN_ADC_READING_MV) / 2.0)
        {

            state = RIGHT_HOLYFUCK_LINE_STATE;
            magnitude = 0.0f; // Stop forward motion
            direction = 0.7f; // Stop PID control and slowly turn left at a constant rate
        }
        else {
            // ESP_LOGI(TAG, "Line following state logic error");
            state = ERROR_STATE;
        }

        // ESP_LOGI(TAG, "Line position: %f, direction: %f, mag: %f", line_position, direction,
        //     magnitude);
        
        // Update motor control
        set_motor_control(drive_params.motors, magnitude, direction);
        
        // Wait for next sample period
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(drive_params.sample_period_ms));
    }
}

// Initialize drive system
esp_err_t drive_sys_init(drive_sys_params_t *drive_sys_params)
{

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

    ESP_LOGI(TAG, "Drive system initialized - Sample period: %lu ms", drive_sys_params->sample_period_ms);

    BaseType_t ret = xTaskCreate(line_following_task, "line_follow", 4096, NULL,
        5, // Priority
        NULL);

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