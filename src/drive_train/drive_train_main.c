//
// Created by Joshua Himmens on 2025-06-12.
//
#ifdef DRIVE_TRAIN

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "blinky.h"
#include "cJSON.h"
#include "drive_system.h"
#include "h_bridge.h"
#include "irs.h"
#include "pid.h"
#include "serial_protocol.h"

#define BLINKY_PIN 2
#define ENABLE_WIFI 0 // Disabled to use ADC2
#define USE_MANUAL_DRIVE 1

const char *TAG = "main_drive_train";

ir_sensor_t line_follow_1_ir = {.name = "line_follow_1", /* tag that appears in the log   */
    .adc_unit = ADC_UNIT_1,                              /* because GPIO25 lives on ADC2  */
    .analog_ch = ADC_CHANNEL_0,                         /* GPIO25 -> CH8                 */
    .bitwidth = ADC_BITWIDTH_12,                         /* 0-4095                        */
    .atten = ADC_ATTEN_DB_11,                            /* full 0-3.3 V scale            */
    .v_black_mv = 2500,
    .v_white_mv = 100};
ir_sensor_t line_follow_2_ir = {.name = "line_follow_2", /* tag that appears in the log   */
    .adc_unit = ADC_UNIT_1,                              /* because GPIO25 lives on ADC2  */
    .analog_ch = ADC_CHANNEL_3,                         /* GPIO26 -> CH9                 */
    .bitwidth = ADC_BITWIDTH_12,                         /* 0-4095                        */
    .atten = ADC_ATTEN_DB_11,                            /* full 0-3.3 V scale            */
    .v_black_mv = 2500,
    .v_white_mv = 100};

// Static control parameters
static PID drive_pid;
static float drive_magnitude = 0.0f;
static float direction = 0.0f;
static bool motor_enable = true;

// Motor state for telemetry

// Callback functions for websocket server
static void get_pid_params(float *kp, float *ki, float *kd) {
    if (kp)
        *kp = drive_pid.Kp;
    if (ki)
        *ki = drive_pid.Ki;
    if (kd)
        *kd = drive_pid.Kd;
}

static void set_pid_params(float kp, float ki, float kd) {
    drive_pid.Kp = kp;
    drive_pid.Ki = ki;
    drive_pid.Kd = kd;
    ESP_LOGI(TAG, "PID params updated via callback - Kp: %.2f, Ki: %.2f, Kd: %.2f", kp, ki, kd);
}
static h_bridge_handle_t drive_motors;
static float motor_left_speed = 0.0f;
static float motor_right_speed = 0.0f;

#if !USE_MANUAL_DRIVE

/* --------Line Following Cookage START ------- */
/**
 * TODO: change line following to state based
 * i.e., 5 states: 
 * - on_line_state
 * - left_line_state
 * - right_line_state
 * - left_HOLYFUCK_line_state
 * - right_HOLYFUCK_line_state
 * 
 * SUDO CODE: 
 * a = left minus right
 * if y < a < x then on_line_state
 * if x < a < z then left_on_line_state and set small right turn rate
 * if y > a > t then right_on_line_state and set small left turn rate
 * if z < a then left_HOLYFUCK_on_line_state and set large right turn rate (OR STOP AND TURN ONLY)
 * if t > a then right_HOLYFUCK_on_line_state and set large left turn rate (OR STOP AND TURN ONLY)
 * 
 * NOTE: sensors MUST be percise and dynamic for this to work
 * - add pots to calibrate sensor voltages
 * - move IR closer together?
 * - make shroud smaller so IR have more dynamic view of the environment
 */
// Line sensor input function for PID mode
float get_line_position() {
    // Read both IR sensors
    ir_sensor_read(&line_follow_1_ir);
    ir_sensor_read(&line_follow_2_ir);

    float diff = (float)line_follow_1_ir.curr_v_mv - (float)line_follow_2_ir.curr_v_mv;
    return diff / 100.0f;
}
#endif

// Task to update control parameters from WebSocket
void control_params_task(void *pvParameters) {
    while (1) {
        robot_control_params_t *params = websocket_get_control_params();
        if (params) {
            // PID params are now updated via websocket callback
            drive_magnitude = params->magnitude;

            // Update sensor calibration values
            line_follow_1_ir.v_black_mv = params->v_black_mv_sensor1;
            line_follow_1_ir.v_white_mv = params->v_white_mv_sensor1;
            line_follow_2_ir.v_black_mv = params->v_black_mv_sensor2;
            line_follow_2_ir.v_white_mv = params->v_white_mv_sensor2;

#if USE_MANUAL_DRIVE
            // In manual mode, swap the controls because the UI labels are reversed
            direction = params->magnitude;   // UI "Magnitude" slider controls turning
            float speed = params->direction; // UI "Direction" slider controls forward/back
            // ESP_LOGI(TAG, "Manual mode - Speed: %.2f, Direction: %.2f",
            //          speed, direction);
            // Manual control - directly set motor speed and direction from web
            if (drive_motors.initialized && motor_enable) {
                set_motor_control(&drive_motors, speed, direction);
            }
#endif
            vTaskDelay(pdMS_TO_TICKS(100)); // Update every 100ms
            ESP_LOGI(
                TAG, "Voltages: %d %d", line_follow_1_ir.curr_v_mv, line_follow_2_ir.curr_v_mv);
        }
    }
}

// Task to broadcast telemetry data
void telemetry_task(void *pvParameters) {
    while (1) {
        // Create telemetry JSON
        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "type", "telemetry");
        cJSON_AddNumberToObject(root, "timestamp", xTaskGetTickCount());

        cJSON *data = cJSON_CreateObject();
        cJSON_AddItemToObject(root, "data", data);

        // Motor data
        cJSON *telemetry = cJSON_CreateObject();
        cJSON_AddNumberToObject(telemetry, "left_motor_actual", motor_left_speed);
        cJSON_AddNumberToObject(telemetry, "right_motor_actual", motor_right_speed);

        // IR sensor data
        cJSON_AddNumberToObject(telemetry, "sensor1_mv", line_follow_1_ir.curr_v_mv);
        cJSON_AddNumberToObject(telemetry, "sensor1_percentage", line_follow_1_ir.curr_percentage);
        cJSON_AddNumberToObject(telemetry, "sensor2_mv", line_follow_2_ir.curr_v_mv);
        cJSON_AddNumberToObject(telemetry, "sensor2_percentage", line_follow_2_ir.curr_percentage);

        cJSON_AddItemToObject(root, "telemetry", telemetry);

        // Control parameters
        cJSON *config_options = cJSON_CreateObject();
        cJSON_AddNumberToObject(config_options, "drive_kp", drive_pid.Kp);
        cJSON_AddNumberToObject(config_options, "drive_ki", drive_pid.Ki);
        cJSON_AddNumberToObject(config_options, "error", drive_pid.error);
        cJSON_AddNumberToObject(config_options, "integral", drive_pid.integral);
        cJSON_AddNumberToObject(config_options, "prev_input", drive_pid.prev_input);
        cJSON_AddNumberToObject(config_options, "drive_magnitude", drive_magnitude);
        cJSON_AddNumberToObject(config_options, "direction", direction);
        cJSON_AddBoolToObject(config_options, "motor_enable", motor_enable);
        cJSON_AddStringToObject(config_options, "mode", USE_MANUAL_DRIVE ? "manual" : "pid");
        cJSON_AddItemToObject(root, "config_options", config_options);

        // Convert to string and broadcast
        char *json_str = cJSON_PrintUnformatted(root);
        if (json_str) {
            websocket_broadcast_telemetry(json_str);
            free(json_str);
        }

        cJSON_Delete(root);

        vTaskDelay(pdMS_TO_TICKS(500)); // Send telemetry at 2Hz
    }
}

// cppcheck-suppress unusedFunction
void app_main(void) {
#if ENABLE_WIFI
    // Initialize WiFi in Access Point mode
    ESP_LOGI(TAG, "Initializing WiFi Access Point...");
    esp_err_t wifi_ret = wifi_init_softap();
    if (wifi_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize WiFi: %s", esp_err_to_name(wifi_ret));
    }

    // Start WebSocket server
    ESP_LOGI(TAG, "Starting WebSocket server...");
    esp_err_t ws_ret = websocket_server_init(get_pid_params, set_pid_params);
    if (ws_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start WebSocket server: %s", esp_err_to_name(ws_ret));
    }
#endif

    init_blinky_task(BLINKY_PIN);

    dual_h_bridge_config_t config = {.motor_a_fwd_pwm_pin = GPIO_NUM_4,
        .motor_a_rev_pwm_pin = GPIO_NUM_5,
        .motor_b_fwd_pwm_pin = GPIO_NUM_22,
        .motor_b_rev_pwm_pin = GPIO_NUM_19,
        .motor_a_fwd_pwm_channel = LEDC_CHANNEL_0,
        .motor_a_rev_pwm_channel = LEDC_CHANNEL_1,
        .motor_b_fwd_pwm_channel = LEDC_CHANNEL_2,
        .motor_b_rev_pwm_channel = LEDC_CHANNEL_3,
        .ledc_speed_mode = LEDC_HIGH_SPEED_MODE,
        .motor_pwm_freq = 1000,   // 1 kHz PWM frequency
        .pwm_rise_time = 0.0000f, // no rise time compensation
        .ledc_timer_number = LEDC_TIMER_0};

    ESP_LOGI(TAG, "About to initialize H-bridge");

    esp_err_t ret = h_bridge_init(&drive_motors, &config);

    vTaskDelay(pdMS_TO_TICKS(1000)); // Delay to get logs outputting

    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Drive motors initialized");
        set_motor_control(&drive_motors, 0, 0);
    } else {
        ESP_LOGE(TAG, "Failed to initialize drive motors: %s", esp_err_to_name(ret));
    }

    ESP_LOGI(TAG, "Drive train example running");

#if USE_MANUAL_DRIVE
    ESP_LOGI(TAG, "Starting in MANUAL DRIVE mode - control via web interface");
#else
    ESP_LOGI(TAG, "Starting in PID CONTROL mode - automatic line following");

    PID_Config pid_cfg = {
        .Kp = 0.002f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .out_min = -20.0f,
        .out_max = 20.0f // TODO: TUNE THESE!
    };
    pid_init(&drive_pid, &pid_cfg);

    esp_err_t drive_ret = drive_system_init(
        &drive_pid, get_line_position, &drive_motors, &drive_magnitude, &motor_enable,
        20 // 20ms = 50Hz control loop
    );

    if (drive_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize drive system");
    }
#endif // USE_MANUAL_DRIVE

#if ENABLE_WIFI
    // xTaskCreate(control_params_task, "control_params", 2048, NULL, 5, NULL);
    // xTaskCreate(telemetry_task, "telemetry", 4096, NULL, 5, NULL);

#endif // ENABLE_WIFI

    // Initialize IR sensors
    ir_sensor_init(&line_follow_1_ir);
    ir_sensor_init(&line_follow_2_ir);
}

/* ----- Helper functions (this shouldnt be nessisary, if you have time refactor this file) ----- */

// Helper to get line following IR1's voltage reading
float read_IR1_line_following(void)
{
    ir_sensor_read(&line_follow_1_ir);
    return ir_sensor_get_mv(&line_follow_1_ir);
}

// Helper to get line following IR2's voltage reading
float read_IR2_line_following(void)
{
    ir_sensor_read(&line_follow_2_ir);
    return ir_sensor_get_mv(&line_follow_2_ir);
}

#endif // DRIVE_TRAIN
