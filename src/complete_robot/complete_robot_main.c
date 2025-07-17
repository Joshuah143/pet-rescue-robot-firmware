//
// Created by Joshua Himmens on 2025-06-12.
//
#ifdef COMPLETE_ROBOT

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_err.h"
#include "esp_adc/adc_oneshot.h"

#include "arm_control.h"
#include "blinky.h"
#include "cJSON.h"
#include "cont_servos.h"
#include "drive_system.h"
#include "h_bridge.h"
#include "irs.h"
#include "pid.h"
#include "pot.h"
#include "serial_protocol.h"
#include "adc_manager.h"
#include "esp_log.h"

#define BLINKY_PIN 2
#define USE_MANUAL_DRIVE 1

const char *TAG = "main_drive_train";

ir_sensor_t line_follow_1_ir = {.name = "line_follow_1", /* tag that appears in the log   */
    .adc_unit = ADC_UNIT_1,                              /* because GPIO25 lives on ADC2  */
    .analog_ch = ADC_CHANNEL_0,                         /* GPIO25 -> CH8                 */
    .bitwidth = ADC_BITWIDTH_12,                         /* 0-4095                        */
    .atten = ADC_ATTEN_DB_12,                            /* full 0-3.3 V scale            */
    .v_black_mv = 2500,
    .v_white_mv = 100};
ir_sensor_t line_follow_2_ir = {.name = "line_follow_2", /* tag that appears in the log   */
    .adc_unit = ADC_UNIT_1,                              /* because GPIO25 lives on ADC2  */
    .analog_ch = ADC_CHANNEL_3,                         /* GPIO26 -> CH9                 */
    .bitwidth = ADC_BITWIDTH_12,                         /* 0-4095                        */
    .atten = ADC_ATTEN_DB_12,                            /* full 0-3.3 V scale            */
    .v_black_mv = 2500,
    .v_white_mv = 100};

// Static control parameters
static PID drive_pid;
static float drive_magnitude = 0.0f;
static float direction = 0.0f;
static bool motor_enable = true;

// Arm control hardware
static cont_servo_handle_t arm_servo;
static pot_handle_t arm_pot;
static arm_control_target_t arm_target = {
    .target_angle = 0.0f,
    .deadband = 5.0f
};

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
// Line sensor input function for PID mode
float get_line_position() {
    // Read both IR sensors
    ir_sensor_read(&line_follow_1_ir);
    ir_sensor_read(&line_follow_2_ir);

    float diff = (float)line_follow_1_ir.curr_v_mv - (float)line_follow_2_ir.curr_v_mv;
    return diff / 100.0f;
}
#endif

// Task to update control parameters from Serial
void control_params_task(void *pvParameters) {
    while (1) {
        serial_control_params_t *params = serial_protocol_get_control_params();
        if (params) {
            // PID params are now updated via serial callback
            drive_magnitude = params->magnitude;

            // Update sensor calibration values
            line_follow_1_ir.v_black_mv = params->v_black_mv_sensor1;
            line_follow_1_ir.v_white_mv = params->v_white_mv_sensor1;
            line_follow_2_ir.v_black_mv = params->v_black_mv_sensor2;
            line_follow_2_ir.v_white_mv = params->v_white_mv_sensor2;

#if USE_MANUAL_DRIVE
            // In manual mode, use serial control values
            float speed = params->magnitude;  // Speed from magnitude slider
            direction = params->direction;    // Direction from direction slider
            // Manual control - directly set motor speed and direction from serial
            if (drive_motors.initialized && motor_enable) {
                set_motor_control(&drive_motors, speed, direction);
            }
            
            // Update arm control target angle in manual mode
            arm_control_set_target(params->arm_target_angle);
#endif
            vTaskDelay(pdMS_TO_TICKS(100)); // Update every 100ms
        }
    }
}

// Task to broadcast telemetry data
void telemetry_task(void *pvParameters) {
    while (1) {
        // Refresh actual motor speeds before sending telemetry
        h_bridge_get_last_speeds(&drive_motors, &motor_left_speed, &motor_right_speed);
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
        
        // Arm control data
        float arm_current_angle = 0.0f;
        float arm_target_angle = 0.0f;
        arm_control_get_status(&arm_current_angle, &arm_target_angle);
        cJSON_AddNumberToObject(telemetry, "arm_current_angle", arm_current_angle);
        cJSON_AddNumberToObject(telemetry, "arm_target_angle", arm_target_angle);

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

        // Convert to string and send via serial
        char *json_str = cJSON_PrintUnformatted(root);
        if (json_str) {
            serial_protocol_send_telemetry(json_str);
            free(json_str);
        }

        cJSON_Delete(root);

        vTaskDelay(pdMS_TO_TICKS(500)); // Send telemetry at 2Hz
    }
}

// Custom log function that uses vprintf for logs
static int custom_log_vprintf(const char *fmt, va_list args) {
    // Use standard vprintf which goes to UART0 but won't interfere with our protocol
    // The logs will appear between JSON frames, not in the middle of them
    return vprintf(fmt, args);
}

// cppcheck-suppress unusedFunction
void app_main(void) {
    // Set custom log output to ensure logs don't interfere with serial protocol
    esp_log_set_vprintf(custom_log_vprintf);
    
    // Reduce logging from noisy components
    esp_log_level_set("pot", ESP_LOG_ERROR);
    esp_log_level_set("arm_control", ESP_LOG_WARN);
    
    // Initialize ADC manager first
    ESP_LOGI(TAG, "Initializing ADC manager...");
    esp_err_t adc_ret = adc_manager_init();
    if (adc_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize ADC manager: %s", esp_err_to_name(adc_ret));
        return;
    }

    // Initialize Serial Protocol instead of WiFi
    ESP_LOGI(TAG, "Initializing Serial Protocol...");
    esp_err_t serial_ret = serial_protocol_init(get_pid_params, set_pid_params);
    if (serial_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize serial protocol: %s", esp_err_to_name(serial_ret));
    }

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
        .Kp = 0.02f,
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

    // Create control and telemetry tasks for serial communication
    xTaskCreate(control_params_task, "control_params", 2048, NULL, 5, NULL);
    xTaskCreate(telemetry_task, "telemetry", 4096, NULL, 5, NULL);

    // Initialize IR sensors
    ir_sensor_init(&line_follow_1_ir);
    ir_sensor_init(&line_follow_2_ir);
    
    // Initialize arm control hardware
    // Configure potentiometer
    pot_config_t pot_config = {
        .gpio_pin = GPIO_NUM_25,        // ADC2_CH8
        .adc_unit = ADC_UNIT_2,
        .adc_channel = ADC_CHANNEL_8,
        .max_angle_degrees = 330
    };
    
    esp_err_t pot_ret = pot_init(&arm_pot, &pot_config);
    if (pot_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize arm potentiometer: %s", esp_err_to_name(pot_ret));
    }
    
    // Configure continuous servo
    cont_servo_config_t servo_config = {
        .gpio_num = GPIO_NUM_33,
        .channel = LEDC_CHANNEL_4,
        .timer = LEDC_TIMER_1
    };
    
    esp_err_t servo_ret = cont_servo_init(&servo_config, &arm_servo);
    if (servo_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize arm servo: %s", esp_err_to_name(servo_ret));
    }
    
    
    esp_err_t arm_ret = arm_control_init(&arm_servo, &arm_pot, &arm_target, 20); // 20ms = 50Hz
    if (arm_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize arm control: %s", esp_err_to_name(arm_ret));
    } else {
        ESP_LOGI(TAG, "Arm control initialized successfully");
    }
    
}

#endif // COMPLETE_ROBOT
