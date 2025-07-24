//
// Created by Joshua Himmens on 2025-06-12.
//
#ifdef COMPLETE_ROBOT

#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "adc_manager.h"
#include "arm_control.h"
#include "blinky.h"
#include "cJSON.h"
#include "cont_servos.h"
#include "drive_system.h"
#include "encoder.h"
#include "h_bridge.h"
#include "irs.h"
#include "mg90s_servos.h"
#include "pid.h"
#include "pot.h"
#include "serial_protocol.h"

#define BLINKY_PIN 2
#define USE_MANUAL_DRIVE 1

const char *TAG = "main_drive_train";

ir_sensor_t line_follow_1_ir = {.name = "line_follow_1", /* tag that appears in the log   */
    .adc_unit = ADC_UNIT_1,                              /* because GPIO25 lives on ADC2  */
    .analog_ch = ADC_CHANNEL_0,                          /* GPIO25 -> CH8                 */
    .bitwidth = ADC_BITWIDTH_12,                         /* 0-4095                        */
    .atten = ADC_ATTEN_DB_11,                            /* full 0-3.3 V scale            */
    .v_black_mv = 2500,
    .v_white_mv = 100};
ir_sensor_t line_follow_2_ir = {.name = "line_follow_2", /* tag that appears in the log   */
    .adc_unit = ADC_UNIT_1,                              /* because GPIO25 lives on ADC2  */
    .analog_ch = ADC_CHANNEL_3,                          /* GPIO26 -> CH9                 */
    .bitwidth = ADC_BITWIDTH_12,                         /* 0-4095                        */
    .atten = ADC_ATTEN_DB_11,                            /* full 0-3.3 V scale            */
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
    .deadband = 2.0f // Reduced from 5.0f for tighter control
};

// Vertical control hardware
static encoder_handle_t vertical_encoder;
static single_h_bridge_handle_t vertical_h_bridge;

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
            float speed = params->magnitude; // Speed from magnitude slider
            direction = params->direction;   // Direction from direction slider
            // Manual control - directly set motor speed and direction from serial
            if (drive_motors.initialized && motor_enable) {
                set_motor_control(&drive_motors, speed, direction);
            }

            // Update arm control target angle in manual mode
            arm_control_set_target(params->arm_target_angle);

            // Update vertical control parameters
            arm_control_set_vertical_target(params->vertical_target_height);
            arm_control_set_vertical_duty_cycles(
                params->vertical_up_duty, params->vertical_down_duty);

            // Check for home vertical request
            if (params->home_vertical_request) {
                ESP_LOGI(TAG, "Executing home vertical command");
                arm_control_home_vertical();
                params->home_vertical_request = false; // Clear the flag
            }

            // Update servo angles
            arm_control_set_claw_servo_angle(params->claw_servo_angle);
            arm_control_set_extension_servo_angle(params->extension_servo_angle);
#endif
            vTaskDelay(pdMS_TO_TICKS(100)); // Update every 100ms
        }
    }
}

// Task to broadcast telemetry data
void telemetry_task(void *pvParameters) {
    while (1) {
#if USE_MANUAL_DRIVE
        // in manual drive, we need the ability to read the line sensors which doesnt happen since the drive system task is not running
        ir_sensor_read(&line_follow_1_ir);
        ir_sensor_read(&line_follow_2_ir);
#endif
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

        // Vertical control data
        float vertical_current_height = 0.0f;
        float vertical_target_height = 0.0f;
        arm_control_get_vertical_status(&vertical_current_height, &vertical_target_height);
        cJSON_AddNumberToObject(telemetry, "vertical_current_height", vertical_current_height);
        cJSON_AddNumberToObject(telemetry, "vertical_target_height", vertical_target_height);
        
        // Encoder debug data
        uint32_t encoder_interrupts = encoder_get_interrupt_count(&vertical_encoder);
        int32_t encoder_position = encoder_get_position(&vertical_encoder);
        uint32_t invalid_count = 0;
        if (vertical_encoder.initialized) {
            invalid_count = vertical_encoder.invalid_transitions;
        }
        cJSON_AddNumberToObject(telemetry, "encoder_interrupts", encoder_interrupts);
        cJSON_AddNumberToObject(telemetry, "encoder_position", encoder_position);
        cJSON_AddNumberToObject(telemetry, "encoder_invalid", invalid_count);
        cJSON_AddNumberToObject(telemetry, "encoder_valid", encoder_interrupts - invalid_count);

        // Servo control data
        float claw_servo_angle = 0.0f;
        float extension_servo_angle = 0.0f;
        arm_control_get_servo_angles(&claw_servo_angle, &extension_servo_angle);
        cJSON_AddNumberToObject(telemetry, "claw_servo_angle", claw_servo_angle);
        cJSON_AddNumberToObject(telemetry, "extension_servo_angle", extension_servo_angle);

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

    dual_h_bridge_config_t config = {.motor_a_fwd_pwm_pin = GPIO_NUM_22,
        .motor_a_rev_pwm_pin = GPIO_NUM_19,
        .motor_b_fwd_pwm_pin = GPIO_NUM_5,
        .motor_b_rev_pwm_pin = GPIO_NUM_4,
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

    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Drive motors initialized");
        set_motor_control(&drive_motors, 0, 0);
    } else {
        ESP_LOGE(TAG, "Failed to initialize drive motors: %s", esp_err_to_name(ret));
    }

    ESP_LOGI(TAG, "Drive train example running");

#if USE_MANUAL_DRIVE
    ESP_LOGI(TAG, "Starting in MANUAL DRIVE mode");
#else
    ESP_LOGI(TAG, "Starting in AUTONOMOUS mode");

    PID_Config pid_cfg = {
        .Kp = 0.02f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .out_min = -2.0f, // Limit turn rate
        .out_max = 2.0f   // Limit turn rate
    };
    pid_init(&drive_pid, &pid_cfg);

    // Initialize autonomous control instead of drive system
    autonomous_config_t auto_config = {.drive_motors = &drive_motors,
        .line_pid = &drive_pid,
        .drive_magnitude = &drive_magnitude,
        .motor_enable = &motor_enable,
        .get_line_position = get_line_position};

    esp_err_t auto_ret = autonomous_control_init(&auto_config);
    if (auto_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize autonomous control");
    } else {
        ESP_LOGI(TAG, "Autonomous control initialized");

        // Example autonomous sequence - customize this!
        robot_action_t example_sequence[] = {// Follow line for 2 seconds at speed 1.0
            {.state = STATE_LINE_FOLLOW,
                .params.line_follow = {.duration_ms = 2000, .magnitude = 1.0f}},
            // Turn 90 degrees right
            {.state = STATE_TURN_TO_ANGLE, .params.turn = {.turn_degrees = 90.0f, .speed = 1.0f}},
            // Move arm to 45 degrees
            {.state = STATE_MOVE_ARM,
                .params.arm_move = {.target_angle = 45.0f, .timeout_ms = 3000}},
            // Wait 1 second
            {.state = STATE_WAIT, .params.wait = {.wait_time_ms = 1000}},
            // Follow line for 3 seconds at speed 0.8
            {.state = STATE_LINE_FOLLOW,
                .params.line_follow = {.duration_ms = 3000, .magnitude = 0.8f}}};

        // Start the example sequence
        autonomous_start_sequence(
            example_sequence, sizeof(example_sequence) / sizeof(robot_action_t));
    }
#endif // USE_MANUAL_DRIVE

    // Initialize IR sensors
    ir_sensor_init(&line_follow_1_ir);
    ir_sensor_init(&line_follow_2_ir);
    
    // Create control and telemetry tasks for serial communication
    xTaskCreate(control_params_task, "control_params", 2048, NULL, 5, NULL);
    xTaskCreate(telemetry_task, "telemetry", 4096, NULL, 5, NULL);

    // Create control and telemetry tasks for serial communication
    xTaskCreate(control_params_task, "control_params", 2048, NULL, 5, NULL);
    xTaskCreate(telemetry_task, "telemetry", 4096, NULL, 5, NULL);

    // Initialize arm control hardware
    // Configure potentiometer
    pot_config_t pot_config = {.gpio_pin = GPIO_NUM_25, // ADC2_CH8
        .adc_unit = ADC_UNIT_2,
        .adc_channel = ADC_CHANNEL_8,
        .max_angle_degrees = 330};

    esp_err_t pot_ret = pot_init(&arm_pot, &pot_config);
    if (pot_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize arm potentiometer: %s", esp_err_to_name(pot_ret));
    }

    // Configure continuous servo
    cont_servo_config_t cont_servo_config = {
        .gpio_num = GPIO_NUM_32,   // NOTE: 35 cannot be used, 1 is next to it
        .channel = LEDC_CHANNEL_7, // Use channel 7 to avoid conflicts
        .timer = LEDC_TIMER_1};

    esp_err_t cont_servo_ret = cont_servo_init(&cont_servo_config, &arm_servo);
    if (cont_servo_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize arm servo: %s", esp_err_to_name(cont_servo_ret));
    }

    esp_err_t arm_ret = arm_control_init(&arm_servo, &arm_pot, &arm_target, 20); // 20ms = 50Hz
    if (arm_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize arm control: %s", esp_err_to_name(arm_ret));
    } else {
        ESP_LOGI(TAG, "Arm control initialized successfully");
    }

    // Initialize vertical control hardware
    // Configure encoder for vertical position
    encoder_config_t encoder_config = {
        .pin_a = GPIO_NUM_10,
        .pin_b = GPIO_NUM_9,
        .counts_per_rotation = 24 // 24 CPR with 4 transitions = 96 total counts per rotation
    };

    esp_err_t encoder_ret = encoder_init(&vertical_encoder, &encoder_config);
    if (encoder_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize vertical encoder: %s", esp_err_to_name(encoder_ret));
    }

    // Configure single H-bridge for vertical motor
    single_h_bridge_config_t vertical_h_bridge_config = {
        .motor_fwd_pwm_pin = GPIO_NUM_14, // Forward pin
        .motor_rev_pwm_pin = GPIO_NUM_12, // Reverse pin
        .motor_fwd_pwm_channel = LEDC_CHANNEL_5,
        .motor_rev_pwm_channel = LEDC_CHANNEL_6,
        .ledc_speed_mode = LEDC_HIGH_SPEED_MODE,
        .motor_pwm_freq = 1000,
        .pwm_rise_time = 0.0f,
        .ledc_timer_number = LEDC_TIMER_2};

    esp_err_t vertical_h_ret = single_h_bridge_init(&vertical_h_bridge, &vertical_h_bridge_config);
    if (vertical_h_ret != ESP_OK) {
        ESP_LOGE(
            TAG, "Failed to initialize vertical H-bridge: %s", esp_err_to_name(vertical_h_ret));
    }

    // Initialize vertical control with default parameters
    vertical_control_target_t vertical_target = {
        .target_height = 0.0f,
        .deadband = 5.0f,
        .up_duty_cycle = 0.9f,  // 90% duty cycle for up movement
        .down_duty_cycle = 0.9f // 90% duty cycle for down movement
    };

    esp_err_t vertical_ret = arm_control_init_vertical(&vertical_encoder, &vertical_h_bridge,
        GPIO_NUM_21, // Limit switch pin
        &vertical_target);

    if (vertical_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize vertical control: %s", esp_err_to_name(vertical_ret));
    } else {
        ESP_LOGI(TAG, "Vertical control initialized successfully");
        // home the vertical axis on startup
        // arm_control_home_vertical();
    }

    // Initialize MG90S servos
    ESP_LOGI(TAG, "Initializing MG90S servos...");

    // Claw servo on GPIO 7
    mg90s_config_t claw_servo_config = {
        .gpio_num = GPIO_NUM_7,
        .gpio_trig_num = GPIO_NUM_MAX,
        .channel = LEDC_CHANNEL_4,
        .timer = LEDC_TIMER_1 // Use timer 1 (servos use LEDC_LOW_SPEED_MODE)
    };

    static mg90s_handle_t claw_servo;
    esp_err_t claw_ret = mg90s_init(&claw_servo_config, &claw_servo);
    if (claw_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize claw servo: %s", esp_err_to_name(claw_ret));
    } else {
        g_claw_servo_handle = &claw_servo;
        mg90s_set_angle(&claw_servo, 90.0f); // Center position
        ESP_LOGI(TAG, "Claw servo initialized on GPIO 7");
    }

    // Extension servo
    mg90s_config_t extension_servo_config = {
        .gpio_num = GPIO_NUM_8,
        .gpio_trig_num = GPIO_NUM_MAX,
        .channel = LEDC_CHANNEL_5,
        .timer = LEDC_TIMER_1 // Same timer as claw servo
    };

    static mg90s_handle_t extension_servo;
    esp_err_t extension_ret = mg90s_init(&extension_servo_config, &extension_servo);
    if (extension_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize extension servo: %s", esp_err_to_name(extension_ret));
    } else {
        g_extension_servo_handle = &extension_servo;
        mg90s_set_angle(&extension_servo, 90.0f); // Center position
        ESP_LOGI(TAG, "Extension servo initialized on GPIO 8");

        // Test servo movement
        ESP_LOGI(TAG, "Testing extension servo movement...");
        vTaskDelay(pdMS_TO_TICKS(500));
        mg90s_set_angle(&extension_servo, 0.0f);
        vTaskDelay(pdMS_TO_TICKS(1000));
        mg90s_set_angle(&extension_servo, 180.0f);
        vTaskDelay(pdMS_TO_TICKS(1000));
        mg90s_set_angle(&extension_servo, 90.0f);
    }
}

#endif // COMPLETE_ROBOT
