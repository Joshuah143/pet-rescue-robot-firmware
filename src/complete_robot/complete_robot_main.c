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
#include "stdnoreturn.h"
#include "sweep.h"

#define BLINKY_PIN 2
#define USE_MANUAL_DRIVE 0

const char *TAG = "main_drive_train";

ir_sensor_t wall_detect_ir = {.name = "wall_detect_ir",
    .adc_unit = ADC_UNIT_1,
    .analog_ch = ADC_CHANNEL_2,
    .bitwidth = ADC_BITWIDTH_12,
    .atten = ADC_ATTEN_DB_12,
    .v_black_mv = 2500,
    .v_white_mv = 100};
// IR for line follow
ir_sensor_t left_line_follow_ir = {.name = "line_follow_left",
    .adc_unit = ADC_UNIT_1,
    .analog_ch = ADC_CHANNEL_0,
    .bitwidth = ADC_BITWIDTH_12,
    .atten = ADC_ATTEN_DB_12,
    .v_black_mv = 2500,
    .v_white_mv = 100};
ir_sensor_t right_line_follow_ir = {.name = "line_follow_right",
    .adc_unit = ADC_UNIT_1,
    .analog_ch = ADC_CHANNEL_3,
    .bitwidth = ADC_BITWIDTH_12,
    .atten = ADC_ATTEN_DB_12,
    .v_black_mv = 2500,
    .v_white_mv = 100};

// IR for item detection
ir_sensor_t left_detection_ir = {.name = "detection_left",
    .adc_unit = ADC_UNIT_1,
    .analog_ch = ADC_CHANNEL_5,
    .bitwidth = ADC_BITWIDTH_12,
    .atten = ADC_ATTEN_DB_12,
    .v_black_mv = 2500,
    .v_white_mv = 100};
ir_sensor_t right_detection_ir = {.name = "detection_right",
    .adc_unit = ADC_UNIT_1,
    .analog_ch = ADC_CHANNEL_0,
    .bitwidth = ADC_BITWIDTH_12,
    .atten = ADC_ATTEN_DB_12,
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

// Vertical control hardware
static encoder_handle_t vertical_encoder;
static single_h_bridge_handle_t vertical_h_bridge;

static h_bridge_handle_t drive_motors;
static float motor_left_speed = 0.0f;
static float motor_right_speed = 0.0f;

// Task to update control parameters from Serial
noreturn void control_params_task(void *pvParameters) {
    while (1) {
        serial_control_params_t *params = serial_protocol_get_control_params();
        if (params) {
            // PID params are now updated via serial callback
            drive_magnitude = params->magnitude;

            drive_pid.Kp = params->drive_kp;
            drive_pid.Ki = params->drive_ki;
            drive_pid.Kd = params->drive_kd;
            //  ESP_LOGI(TAG, "PID params updated via callback - Kp: %.2f, Ki: %.2f, Kd: %.2f", kp, ki, kd);

#if USE_MANUAL_DRIVE
            // In manual mode, use serial control values
            float speed = params->magnitude; // Speed from magnitude slider
            direction = params->direction;   // Direction from direction slider
            // Manual control - directly set motor speed and direction from serial
            if (drive_motors.initialized && motor_enable) {
                set_motor_control(&drive_motors, speed, direction);
            }

            // Update arm control target angle in manual mode
            set_arm_angle(params->arm_target_angle);
            set_arm_height(params->vertical_target_height);
            set_claw_extension(params->extension_servo_angle);
            set_claw_grab(params->claw_servo_angle);


            // Check for home vertical request
            if (params->home_vertical_request) {
                ESP_LOGI(TAG, "Executing home vertical command");
                arm_control_home_vertical();
                params->home_vertical_request = false; // Clear the flag
            }
            
            // Check for sweep request
            if (params->sweep_request) {
                ESP_LOGI(TAG, "Executing sweep for pet command");
                // Call sweep function with the detection IR sensors
                esp_err_t sweep_ret = sweep_for_pet(
                    &left_detection_ir,
                    &right_detection_ir,
                    params->sweep_start_angle,
                    params->sweep_end_angle,
                    params->sweep_arm_extension,
                    params->sweep_speed
                );
                
                if (sweep_ret == ESP_OK) {
                    ESP_LOGI(TAG, "Sweep completed successfully");
                } else {
                    ESP_LOGE(TAG, "Sweep failed: %s", esp_err_to_name(sweep_ret));
                }
                
                params->sweep_request = false; // Clear the flag
            }
#endif
            vTaskDelay(pdMS_TO_TICKS(100)); // Update every 100ms
        }
    }
}

// Task to broadcast telemetry data
noreturn void telemetry_task(void *pvParameters) {
    while (1) {
#if USE_MANUAL_DRIVE
        // in manual drive, we need the ability to read the line sensors which doesnt happen since the drive system task is not running
        ir_sensor_read(&left_line_follow_ir);
        ir_sensor_read(&right_line_follow_ir);
#endif
        // Always read line following irs
        ir_sensor_read(&left_line_follow_ir);
        ir_sensor_read(&right_line_follow_ir);

        // Always read detection sensors
        ir_sensor_read(&left_detection_ir);
        ir_sensor_read(&right_detection_ir);

        // Always read wall detector ir
        ir_sensor_read(&wall_detect_ir);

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
        cJSON_AddNumberToObject(telemetry, "ir_left_mv", left_line_follow_ir.curr_v_mv);
        cJSON_AddNumberToObject(telemetry, "ir_right_mv", right_line_follow_ir.curr_v_mv);
        cJSON_AddNumberToObject(telemetry, "wall_detect_ir", wall_detect_ir.curr_v_mv);
        cJSON_AddNumberToObject(telemetry, "ir_left_detection_mv", left_detection_ir.curr_v_mv);
        cJSON_AddNumberToObject(telemetry, "ir_right_detection_mv", right_detection_ir.curr_v_mv);

        // Add drive loop counter to see if task is running
#if !USE_MANUAL_DRIVE
        const line_follow_state_t state = get_line_state();
        const uint32_t counter = get_drive_loop_counter();
        
        // Debug log to see if these functions are being called
        static uint32_t telem_debug_counter = 0;
        if (telem_debug_counter++ % 10 == 0) {  // Log every 5 seconds (10 * 500ms)
            ESP_LOGE(TAG, "TELEMETRY DEBUG: state=%d, counter=%lu, USE_MANUAL_DRIVE=%d", 
                     (int)state, (unsigned long)counter, USE_MANUAL_DRIVE);
        }
        
        cJSON_AddStringToObject(telemetry, "line_follow_state",
            state == LEFT_LINE_STATE ? "LEFT_LINE" :
            state == RIGHT_LINE_STATE ? "RIGHT_LINE" :
            "ERROR");
        cJSON_AddNumberToObject(telemetry, "drive_loop_counter", counter);
#else
        cJSON_AddNumberToObject(telemetry, "drive_loop_counter", -1);  // -1 indicates manual mode
        cJSON_AddStringToObject(telemetry, "line_follow_state", "MANUAL_MODE");
#endif

        // drive PID
        cJSON_AddNumberToObject(telemetry, "drive_kp", drive_pid.Kp);
        cJSON_AddNumberToObject(telemetry, "drive_ki", drive_pid.Ki);
        cJSON_AddNumberToObject(telemetry, "drive_kd", drive_pid.Kd);

        // Arm control data
        float arm_current_angle = 0.0f;
        float arm_target_angle = 0.0f;
        float vertical_current_height = 0.0f;
        float vertical_target_height = 0.0f;
        float claw_servo_angle = 0.0f;
        float extension_servo_angle = 0.0f;
        arm_control_get_status(
            &arm_current_angle,
            &arm_target_angle,
            &vertical_current_height,
            &vertical_target_height,
            &claw_servo_angle,
            &extension_servo_angle
            );

        cJSON_AddNumberToObject(telemetry, "arm_current_angle", arm_current_angle);
        cJSON_AddNumberToObject(telemetry, "arm_target_angle", arm_target_angle);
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
        cJSON_AddNumberToObject(telemetry, "claw_servo_angle", claw_servo_angle);
        cJSON_AddNumberToObject(telemetry, "extension_servo_angle", extension_servo_angle);

        cJSON_AddItemToObject(root, "telemetry", telemetry);

        // Control parameters
        cJSON *config_options = cJSON_CreateObject();
        cJSON_AddNumberToObject(config_options, "drive_kd", drive_pid.Kd);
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

// cppcheck-suppress unusedFunction
void app_main(void) {
    // Set custom log output to ensure logs don't interfere with serial protocol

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

    // Initialize IR sensors
    ir_sensor_init(&left_line_follow_ir);
    ir_sensor_init(&right_line_follow_ir);
    ir_sensor_init(&left_detection_ir);
    ir_sensor_init(&right_detection_ir);
    ir_sensor_init(&wall_detect_ir);

    ESP_LOGI(TAG, "Initializing Serial Protocol...");
    esp_err_t serial_ret = serial_protocol_init();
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
    ESP_LOGE(TAG, "MANUAL DRIVE MODE - Line following disabled!");
#else
    ESP_LOGI(TAG, "Starting in AUTONOMOUS mode");
    ESP_LOGE(TAG, "AUTONOMOUS MODE - Line following should be enabled!");

    PID_Config pid_cfg = {
        .Kp = 0.0005f,
        .Ki = 0.0f,
        .Kd = 0.0001f,
        .out_min = -0.6f, // Limit turn rate
        .out_max = 0.6f   // Limit turn rate
    };
    pid_init(&drive_pid, &pid_cfg);

    drive_sys_params_t drive_sys_params = {
        .pid_controller = &drive_pid,
        .motors = &drive_motors,
        .magnitude = &drive_magnitude,
        .motor_enable = &motor_enable,
        .sample_period_ms = 10,
        .ir1 = left_line_follow_ir, // left
        .ir2 = right_line_follow_ir, // right
        .wall_detect_ir = wall_detect_ir,
        .right_detection_ir = right_detection_ir,
        .left_detection_ir = left_detection_ir};

#endif // USE_MANUAL_DRIVE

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
    }

    static arm_control_config_t arm_config = {
        .servo = &arm_servo,
        .pot = &arm_pot,
        .encoder = &vertical_encoder,
        .h_bridge = &vertical_h_bridge,
        .grab_servo = &claw_servo,
        .extension_servo = &extension_servo,
        .limit_switch_pin = GPIO_NUM_37, // Limit switch pin
        .sample_period_ms = 20, // 50Hz control loop
        .config_mutex = NULL,
        .homed = false,
        .rotational_deadband = 3.0f, // 3 degrees deadband for rotation
        .vertical_deadband = 10.0f, // 10 units deadband for vertical movement
        .vertical_duty_cycle = 0.9f, // 50% duty cycle for upward movement
        .target = {
            .vertical_target = 0.0f,
            .rotation_target = 0.0f,
            .claw_target_extension = 0.0f,
            .claw_target_opening = 0.0f
        }
    };

    arm_config.config_mutex = xSemaphoreCreateMutex();

    // arm_control_init(&arm_config);

    // esp_err_t homing_ret = arm_control_home_vertical(); // Only returns when homing is complete
    // if (homing_ret != ESP_OK) {
        // ESP_LOGE(TAG, "Vertical homing failed: %s", esp_err_to_name(homing_ret));
        // Optionally abort or retry here
    // } else {
        // ESP_LOGI(TAG, "Vertical homing complete. Proceeding to drive system init.");
        esp_err_t drive_ret = drive_sys_init(&drive_sys_params);
        if (drive_ret == ESP_OK) {
            ESP_LOGI(TAG, "Drive system initialized successfully!");
        } else {
            ESP_LOGE(TAG, "Failed to initialize drive system: %s", esp_err_to_name(drive_ret));
        }
    // }

    // Create control and telemetry tasks for serial communication
    xTaskCreate(control_params_task, "control_params", 2048, NULL, 5, NULL);
    xTaskCreate(telemetry_task, "telemetry", 4096, NULL, 5, NULL);
}

#endif // COMPLETE_ROBOT
