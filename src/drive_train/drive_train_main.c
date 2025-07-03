//
// Created by Joshua Himmens on 2025-06-12.
//
#ifdef DRIVE_TRAIN

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "blinky.h"
#include "irs.h"
#include "h_bridge.h"
#include "wifi_manager.h"
#include "websocket_server.h"
#include "cJSON.h"

#define BLINKY_PIN 2

const char *TAG = "main_drive_train";

// Static control parameters
static float kp = 1.0f;
static float ki = 0.1f; 
static float magnitude = 0.0f;
static float direction = 0.0f;

// Motor state for telemetry
static h_bridge_handle_t drive_motors;
static float motor_left_speed = 0.0f;
static float motor_right_speed = 0.0f;
static float setpoint = 0.0f;

// Task to update control parameters from WebSocket
void control_params_task(void *pvParameters) {
    while (1) {
        robot_control_params_t *params = websocket_get_control_params();
        if (params) {
            kp = params->kp;
            ki = params->ki;
            magnitude = params->magnitude;
            direction = params->direction;
            // ESP_LOGI(TAG, "Control params updated - Kp: %.2f, Ki: %.2f, Magnitude: %.2f, Direction: %.2f", 
            //          kp, ki, magnitude, direction);
        }
        if (drive_motors.initialized) {
            set_motor_control(&drive_motors, magnitude, direction);
        } 
        vTaskDelay(pdMS_TO_TICKS(100)); // Check every second
    }
}

// Task to broadcast telemetry data
void telemetry_task(void *pvParameters) {
    while (1) {
        // Simulate motor speeds (in real application, read from encoders)
        motor_left_speed = magnitude * 100.0f + ((float)(rand() % 10 - 5)) / 10.0f;
        motor_right_speed = magnitude * 100.0f + ((float)(rand() % 10 - 5)) / 10.0f;
        setpoint = magnitude * 100.0f;
        
        // Create telemetry JSON
        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "type", "telemetry");
        cJSON_AddNumberToObject(root, "timestamp", xTaskGetTickCount());
        
        cJSON *data = cJSON_CreateObject();
        cJSON_AddItemToObject(root, "data", data);
        
        // Motor data
        cJSON *motor_left = cJSON_CreateObject();
        cJSON_AddNumberToObject(motor_left, "setpoint", setpoint);
        cJSON_AddNumberToObject(motor_left, "actual", motor_left_speed);
        cJSON_AddNumberToObject(motor_left, "error", setpoint - motor_left_speed);
        cJSON_AddItemToObject(data, "motor_left", motor_left);
        
        cJSON *motor_right = cJSON_CreateObject();
        cJSON_AddNumberToObject(motor_right, "setpoint", setpoint);
        cJSON_AddNumberToObject(motor_right, "actual", motor_right_speed);
        cJSON_AddNumberToObject(motor_right, "error", setpoint - motor_right_speed);
        cJSON_AddItemToObject(data, "motor_right", motor_right);
        
        // Control parameters
        cJSON_AddNumberToObject(data, "kp", kp);
        cJSON_AddNumberToObject(data, "ki", ki);
        cJSON_AddNumberToObject(data, "magnitude", magnitude);
        cJSON_AddNumberToObject(data, "direction", direction);
        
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
    // Initialize WiFi in Access Point mode
    ESP_LOGI(TAG, "Initializing WiFi Access Point...");
    esp_err_t wifi_ret = wifi_init_softap();
    if (wifi_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize WiFi: %s", esp_err_to_name(wifi_ret));
    }

    // Start WebSocket server
    ESP_LOGI(TAG, "Starting WebSocket server...");
    esp_err_t ws_ret = websocket_server_init();
    if (ws_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start WebSocket server: %s", esp_err_to_name(ws_ret));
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
        .motor_pwm_freq = 1000, // 1 kHz PWM frequency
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
    
    // Start control parameters update task
    xTaskCreate(control_params_task, "control_params", 2048, NULL, 5, NULL);
    
    // Start telemetry broadcast task
    xTaskCreate(telemetry_task, "telemetry", 4096, NULL, 5, NULL);

    // Example line following IR usage
     const ir_sensor_t line_follow_1_ir = {
        .name         = "line_follow_1",            /* tag that appears in the log   */
        .adc_unit     = ADC_UNIT_1,               /* because GPIO25 lives on ADC2  */
        .analog_ch    = ADC1_CHANNEL_0,           /* GPIO25 -> CH8                 */
        .width        = ADC_WIDTH_BIT_12,         /* 0-4095                        */
        .atten        = ADC_ATTEN_DB_11,          /* full 0-3.3 V scale            */
        .sample_ms    = 100,                      /* print every 100 ms            */
        .core         = 1,                         /* run the task on core 1        */
        .v_black_mv = 2743,
        .v_white_mv = 304
    };

    const ir_sensor_t line_follow_2_ir = {
        .name         = "line_follow_2",            /* tag that appears in the log   */
        .adc_unit     = ADC_UNIT_1,               /* because GPIO25 lives on ADC2  */
        .analog_ch    = ADC1_CHANNEL_3,           /* GPIO26 -> CH9                 */
        .width        = ADC_WIDTH_BIT_12,         /* 0-4095                        */
        .atten        = ADC_ATTEN_DB_11,          /* full 0-3.3 V scale            */
        .sample_ms    = 100,                      /* print every 100 ms            */
        .core         = 1,                         /* run the task on core 1        */
        .v_black_mv = 2711,
        .v_white_mv = 264
    };

    init_ir_task(&line_follow_1_ir);
    init_ir_task(&line_follow_2_ir);
}

#endif
