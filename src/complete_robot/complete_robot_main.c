#ifdef COMPLETE_ROBOT

#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "adc_manager.h"
#include "arm_direct_control.h"
#include "blinky.h"
#include "cJSON.h"
#include "cont_servos.h"
#include "drive_system.h"
#include "encoder.h"
#include "h_bridge.h"
#include "irs.h"
#include "mg90s_servos.h"
#include "pid.h"
// #include "pot.h"
#include "serial_protocol.h"
#include "stdnoreturn.h"
#include "sweep.h"
#include "arm_ik_control.h"
#include "wall_detection.h"
#include "shooter.h"
#include "basket_aiming.h"

#define BLINKY_PIN 2

const char *TAG = "main_complete_robot";

void auto_control_task(void *pvParameters);

#define GAME_START_PRESSED	( 1 << 0 )
#define WALL_IR_STATE_LOW	( 1 << 1 )
#define WALL_IR_STATE_HIGH ( 1 << 2 )
#define LEFT_IR_STATE_LOW (1 << 3)
#define RIGHT_IR_STATE_LOW (1 << 4)
#define LEFT_IR_STATE_HIGH (1 << 5)
#define RIGHT_IR_STATE_HIGH (1 << 6)

// Arm control hardware
static mg90s_handle_t base_servo;
static mg90s_handle_t shoulder_servo;
static mg90s_handle_t elbow_servo;
static mg90s_handle_t gripper_servo;

// IR for line follow
static ir_sensor_t left_line_follow_ir = {.name = "line_follow_left",
    .adc_unit = ADC_UNIT_1,
    .analog_ch = ADC_CHANNEL_0,
    .bitwidth = ADC_BITWIDTH_12,
    .atten = ADC_ATTEN_DB_12,
    .v_black_mv = 2500,
    .v_white_mv = 100};

static ir_sensor_t right_line_follow_ir = {.name = "line_follow_right",
    .adc_unit = ADC_UNIT_1,
    .analog_ch = ADC_CHANNEL_3,
    .bitwidth = ADC_BITWIDTH_12,
    .atten = ADC_ATTEN_DB_12,
    .v_black_mv = 2500,
    .v_white_mv = 100};

// IR for item detection
static ir_sensor_t right_detection_ir = {.name = "pet_detection_right",
    .adc_unit = ADC_UNIT_1,
    .analog_ch = ADC_CHANNEL_5,
    .bitwidth = ADC_BITWIDTH_12,
    .atten = ADC_ATTEN_DB_12,
    .v_black_mv = 2500,
    .v_white_mv = 100};

static ir_sensor_t left_detection_ir = {.name = "pet_detection_left",
    .adc_unit = ADC_UNIT_2,
    .analog_ch = ADC_CHANNEL_3,
    .bitwidth = ADC_BITWIDTH_12,
    .atten = ADC_ATTEN_DB_12,
    .v_black_mv = 2500,
    .v_white_mv = 100};

// Wall detection IR sensor
static ir_sensor_t wall_ir_sensor = {.name = "wall_detection",
    .adc_unit = ADC_UNIT_1,
    .analog_ch = ADC_CHANNEL_2,
    .bitwidth = ADC_BITWIDTH_12,
    .atten = ADC_ATTEN_DB_12,
    .v_black_mv = 2500,
    .v_white_mv = 100};

static TaskHandle_t drive_task;

/* <---> Arm servo configs <---> */
// Base on GPIO 14
mg90s_config_t base_servo_config = {
    .gpio_num = GPIO_NUM_14,
    .gpio_trig_num = GPIO_NUM_MAX,
    .channel = LEDC_CHANNEL_4,
    .timer = LEDC_TIMER_3};

// Shoulder servo on GPIO 7
mg90s_config_t shoulder_servo_config = {
    .gpio_num = GPIO_NUM_7,
    .gpio_trig_num = GPIO_NUM_MAX,
    .channel = LEDC_CHANNEL_5,
    .timer = LEDC_TIMER_3
};

// Elbow servo on GPIO 8
mg90s_config_t elbow_servo_config = {
    .gpio_num = GPIO_NUM_8,
    .gpio_trig_num = GPIO_NUM_MAX,
    .channel = LEDC_CHANNEL_6,
    .timer = LEDC_TIMER_3};

// Gripper servo on GPIO 32
mg90s_config_t gripper_servo_config = {
    .gpio_num = GPIO_NUM_32,
    .gpio_trig_num = GPIO_NUM_MAX,
    .channel = LEDC_CHANNEL_0,
    .timer = LEDC_TIMER_3};

/* <---> Arm direct configs <---> */
static arm_direct_config_t arm_config = {
    .base_servo = &base_servo,
    .shoulder_servo = &shoulder_servo,
    .elbow_servo = &elbow_servo,
    .gripper_servo = &gripper_servo};

/* <---> Arm IK configs <---> */
arm_ik_config_t arm_ik_config = {
    .base_servo = &base_servo,
    .shoulder_servo = &shoulder_servo,
    .elbow_servo = &elbow_servo,
    .gripper_servo = &gripper_servo,

    .link1_length = 196.85f,
    .link2_length = 146.06f,

    .base_min = 0,
    .base_max = 180,

    .shoulder_min = 0,
    .shoulder_max = 180,

    .elbow_min = 0,
    .elbow_max = 180,

    .shoulder_offset = 90.0f,
    .elbow_offset = 0.0f};

// const gpio_num_t WALL_DETECT_PIN = GPIO_NUM_38; // Wall detection IR pin - Now using ADC
const gpio_num_t GAME_START_PIN = GPIO_NUM_21; // Game start button pin

// Static control parameters
static PID drive_pid;
static float drive_magnitude = 0.0f;
static float direction = 0.0f;
static bool motor_enable = true;

static h_bridge_handle_t drive_motors;
static float motor_left_speed = 0.0f;
static float motor_right_speed = 0.0f;

static EventGroupHandle_t master_event_group = NULL;

// Shooter config
static shooter_handle_t shooter;
static shooter_config_t shooter_config = {
    .gpio_num = GPIO_NUM_13,
};

void IRAM_ATTR game_start_isr_handler(void *arg) {
    BaseType_t xHigherPriorityTaskWoken = pdTRUE; // we want to wake up the task immediately
    xEventGroupSetBitsFromISR(master_event_group, GAME_START_PRESSED, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

// Automatic control task function prototype
noreturn void auto_control_task(void *pvParameters);

// Wall IR ISR handler removed - now using ADC task

// Task to update control parameters from Serial
noreturn void control_params_task(void *pvParameters) {
    while (1) {
        serial_control_params_t *params = serial_protocol_get_control_params();
        if (params) {
            drive_pid.Kp = params->drive_kp;
            drive_pid.Ki = params->drive_ki;
            drive_pid.Kd = params->drive_kd;
            //  ESP_LOGI(TAG, "PID params updated via callback - Kp: %.2f, Ki: %.2f, Kd: %.2f", kp, ki, kd);
#ifdef MANUAL_DRIVE
            drive_magnitude = params->magnitude;
            // In manual mode, use serial control values
            float speed = params->magnitude; // Speed from magnitude slider
            direction = params->direction;   // Direction from direction slider
            // Manual control - directly set motor speed and direction from serial
            if (drive_motors.initialized && motor_enable) {
                set_motor_control(&drive_motors, speed, direction);
            }

            // Update arm servos directly
            arm_direct_set_all(params->base_servo_angle, params->shoulder_servo_angle,
                              params->elbow_servo_angle, params->gripper_servo_angle);

            // Update arm IK directly
            // arm_set_position(params->x_distance, params->y_distance, params->theta_angle);

            // Check for home request
            if (params->home_vertical_request) {
                ESP_LOGI(TAG, "Executing home command");
                params->home_vertical_request = false; // Clear the flag
            }
            
            // Check for sweep request
            if (params->sweep_request) {
                ESP_LOGI(TAG, "Executing sweep for pet command");
                // Call sweep function with the detection IR sensors
                esp_err_t sweep_ret = sweep_for_pet(
                    &left_detection_ir,
                    &right_detection_ir,
                    params->start_base_angle,
                    params->end_base_angle,
                    params->init_shoulder_angle,
                    180.0f,
                    params->init_elbow_angle,
                    params->extended_shoulder_angle,
                    params->extended_elbow_angle,
                    0.0f,
                    params->sweep_speed,
                    params->detection_voltage_mv,
                    0.0f
                );
                
                if (sweep_ret == ESP_OK) {
                    ESP_LOGI(TAG, "Sweep completed successfully");
                } else {
                    ESP_LOGE(TAG, "Sweep failed: %s", esp_err_to_name(sweep_ret));
                }
                
                params->sweep_request = false; // Clear the flag
            }
            
            // Check for game start request
            if (params->game_start_request) {
                ESP_LOGI(TAG, "Executing game start command");
                // Set the game start event bit
                xEventGroupSetBits(master_event_group, GAME_START_PRESSED);
                params->game_start_request = false; // Clear the flag
            }
            
            // Check for shooter control
            if (params->shooter_on) {
                shooter_on(&shooter);
            } else {
                shooter_off(&shooter);
            }
#endif
            vTaskDelay(pdMS_TO_TICKS(100)); // Update every 100ms
        }
    }
}

// Task to broadcast telemetry data
noreturn void telemetry_task(void *pvParameters) {
    while (1) {
#ifdef MANUAL_DRIVE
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
#ifdef AUTO_DRIVE
        // Only get drive system speed if drive system is initialized (autonomous mode)
        cJSON_AddNumberToObject(telemetry, "drive_sys_speed", drive_system_get_magnitude());
#else
        // In manual mode, use the drive_magnitude variable directly
        cJSON_AddNumberToObject(telemetry, "drive_sys_speed", drive_magnitude);
#endif
        // IR sensor data
        cJSON_AddNumberToObject(telemetry, "ir_left_mv", left_line_follow_ir.curr_v_mv);
        cJSON_AddNumberToObject(telemetry, "ir_right_mv", right_line_follow_ir.curr_v_mv);
        cJSON_AddNumberToObject(telemetry, "ir_left_detection_mv", left_detection_ir.curr_v_mv);
        cJSON_AddNumberToObject(telemetry, "ir_right_detection_mv", right_detection_ir.curr_v_mv);
        cJSON_AddNumberToObject(telemetry, "wall_ir_mv", wall_ir_sensor.curr_v_mv);

        EventBits_t event_bits = xEventGroupGetBits(master_event_group);
        cJSON_AddBoolToObject(telemetry, "wall_detected", (event_bits & WALL_IR_STATE_HIGH) != 0); // Wall detection IR state

        bool basket_detected = beacon_is_high();
        cJSON_AddBoolToObject(telemetry, "beacon_detected", basket_detected); // Wall detection IR state

        // Add drive loop counter to see if task is running
#ifdef AUTO_DRIVE
        const line_follow_state_t state = get_line_state();
        const on_line_state_t on_line_state = get_on_line_state();
        
        cJSON_AddStringToObject(telemetry, "line_follow_state",
            state == LEFT_LINE_STATE ? "LEFT_LINE" :
            state == RIGHT_LINE_STATE ? "RIGHT_LINE" :
            "ERROR");

        cJSON_AddStringToObject(telemetry, "line_status",
            on_line_state == ON_LINE_STATE ? "ON_LINE" :
            on_line_state == OFF_LINE_STATE ? "OFF_LINE" :
            "ERROR");


#else
        cJSON_AddNumberToObject(telemetry, "drive_loop_counter", -1);  // -1 indicates manual mode
        cJSON_AddStringToObject(telemetry, "line_follow_state", "MANUAL_MODE");
#endif

        // drive PID
        cJSON_AddNumberToObject(telemetry, "drive_kp", drive_pid.Kp);
        cJSON_AddNumberToObject(telemetry, "drive_ki", drive_pid.Ki);
        cJSON_AddNumberToObject(telemetry, "drive_kd", drive_pid.Kd);

        // Arm servo angle data
        float base_angle = 0.0f;
        float shoulder_angle = 0.0f;
        float elbow_angle = 0.0f;
        float gripper_angle = 0.0f;
        arm_direct_get_angles(&base_angle, &shoulder_angle, &elbow_angle, &gripper_angle);
        
        cJSON_AddNumberToObject(telemetry, "base_servo_angle", base_angle);
        cJSON_AddNumberToObject(telemetry, "shoulder_servo_angle", shoulder_angle);
        cJSON_AddNumberToObject(telemetry, "elbow_servo_angle", elbow_angle);
        cJSON_AddNumberToObject(telemetry, "gripper_servo_angle", gripper_angle);
        
        // Arm IK data
        float x_pos = 0.0f;
        float y_pos = 0.0f;
        float theta_angle = 0.0f;
        arm_get_position(&x_pos, &y_pos, &theta_angle);

        cJSON_AddNumberToObject(telemetry, "x_position", x_pos);
        cJSON_AddNumberToObject(telemetry, "y_position", y_pos);
        cJSON_AddNumberToObject(telemetry, "theta_angle", theta_angle);
        
        // Shooter state
        cJSON_AddBoolToObject(telemetry, "shooter_on", shooter_is_on(&shooter));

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
#ifdef MANUAL_DRIVE
        cJSON_AddStringToObject(config_options, "mode", "manual");
#else
        cJSON_AddStringToObject(config_options, "mode", "pid");
#endif

        cJSON_AddItemToObject(root, "config_options", config_options);

        // Convert to string and send via serial
        char *json_str = cJSON_PrintUnformatted(root);
        if (json_str) {
            serial_protocol_send_telemetry(json_str);
            free(json_str);
        }

        cJSON_Delete(root);

        vTaskDelay(pdMS_TO_TICKS(100)); // Send telemetry at 2Hz
    }
}

// cppcheck-suppress unusedFunction
void app_main(void) {
    master_event_group = xEventGroupCreate();

    // Initialize GPIO for game start button
    gpio_config_t game_start_config = {
        .pin_bit_mask = (1ULL << GAME_START_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE // Trigger on rising edge
    };
    gpio_config(&game_start_config);

    // Install ISR handler for game start button
    gpio_install_isr_service(ESP_INTR_FLAG_DEFAULT);
    gpio_isr_handler_add(GAME_START_PIN, game_start_isr_handler, NULL);

    // Reduce logging from noisy components
    esp_log_level_set("arm_ik_control", ESP_LOG_INFO);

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
    ir_sensor_init(&wall_ir_sensor);

    // initialize beacon tracker
    basket_aiming_init();
    
    // Start wall detection task
    wall_detection_task_start(
        &wall_ir_sensor,
        &left_detection_ir, // left claw IR
        &right_detection_ir, // right claw IR
        master_event_group);
    ESP_LOGI(TAG, "Wall detection task started");

    ESP_LOGI(TAG, "Initializing Serial Protocol...");
    esp_err_t serial_ret = serial_protocol_init();
    if (serial_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize serial protocol: %s", esp_err_to_name(serial_ret));
    }

    init_blinky_task(BLINKY_PIN);

    dual_h_bridge_config_t config = {.motor_a_fwd_pwm_pin = GPIO_NUM_22,
        .motor_a_rev_pwm_pin = GPIO_NUM_5,
        .motor_b_fwd_pwm_pin = GPIO_NUM_19,
        .motor_b_rev_pwm_pin = GPIO_NUM_4,
        .motor_a_fwd_pwm_channel = LEDC_CHANNEL_0,
        .motor_a_rev_pwm_channel = LEDC_CHANNEL_1,
        .motor_b_fwd_pwm_channel = LEDC_CHANNEL_2,
        .motor_b_rev_pwm_channel = LEDC_CHANNEL_3,
        .ledc_speed_mode = LEDC_HIGH_SPEED_MODE,
        .motor_pwm_freq = 500,   // 1 kHz PWM frequency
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

#ifdef MANUAL_DRIVE
    ESP_LOGI(TAG, "Starting in MANUAL DRIVE mode");
    ESP_LOGE(TAG, "MANUAL DRIVE MODE - Line following disabled!");
#else
    ESP_LOGI(TAG, "Starting in AUTONOMOUS mode");
    ESP_LOGE(TAG, "AUTONOMOUS MODE - Line following should be enabled!");
#endif

    PID_Config pid_cfg = {
        .Kp = 0.0002f,
        .Ki = 0.0f,
        .Kd = 0.0002f,
        .out_min = -1.0f, // Limit turn rate
        .out_max = 1.0f // Limit turn rate
    };
    pid_init(&drive_pid, &pid_cfg);

    // Get serial control params pointer for configurable values
    serial_control_params_t *serial_params = serial_protocol_get_control_params();
    
    drive_sys_params_t drive_sys_params = {
        .pid_controller = &drive_pid,
        .motors = &drive_motors,
        .magnitude = &drive_magnitude,
        .motor_enable = &motor_enable,
        .sample_period_ms = 10,
        .ir1 = left_line_follow_ir, // left
        .ir2 = right_line_follow_ir, // right
        .right_detection_ir = right_detection_ir,
        .left_detection_ir = left_detection_ir,
        .return_speed = &serial_params->return_speed,
        .off_line_magnitude = &serial_params->off_line_magnitude};


    

    /* <---------> Initialize arm servos <---------> */

    ESP_LOGI(TAG, "Initializing MG90S servos...");
    
    // Initialize base
    esp_err_t base_ret = mg90s_init(&base_servo_config, &base_servo);
    if (base_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize base servo: %s", esp_err_to_name(base_ret));
    }

    // Initialize shoulder
    esp_err_t shoulder_ret = mg90s_init(&shoulder_servo_config, &shoulder_servo);
    if (shoulder_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize shoulder servo: %s", esp_err_to_name(shoulder_ret));
    }

    // Initialize elbow
    esp_err_t elbow_ret = mg90s_init(&elbow_servo_config, &elbow_servo);
    if (elbow_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize elbow servo: %s", esp_err_to_name(elbow_ret));
    }
    
    // Initialize gripper
    esp_err_t gripper_ret = mg90s_init(&gripper_servo_config, &gripper_servo);
    if (gripper_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize gripper servo: %s", esp_err_to_name(gripper_ret));
    }

    /* <---------> Initialize arm <---------> */

    esp_err_t arm_ret = arm_direct_init(&arm_config);
    if (arm_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize arm direct control: %s", esp_err_to_name(arm_ret));
    }
    
    /* <---------> Initialize IK control <---------> */

    esp_err_t arm_ik_ret = arm_ik_init(&arm_ik_config);
    if (arm_ik_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize arm ik control: %s", esp_err_to_name(arm_ik_ret));
    }

    /* <---------> Initialize shooter <---------> */

    ESP_LOGI(TAG, "Initializing shooter...");
    esp_err_t shooter_ret = shooter_init(&shooter_config, &shooter);
    if (shooter_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize shooter: %s", esp_err_to_name(shooter_ret));
    }

#ifdef AUTO_DRIVE
    drive_task = drive_sys_init(&drive_sys_params);
#endif
    xTaskCreate(control_params_task, "control_params", 4096, NULL, 5, NULL); // Create control task
    xTaskCreate(telemetry_task, "telemetry", 4096, NULL, 5, NULL); // Create telem task

    ESP_LOGI(TAG, "Starting control loop");
#ifdef AUTO_DRIVE
    // Start the autonomous control task
    xTaskCreate(auto_control_task, "auto_control", 4096, NULL, 5, NULL);
#endif

}

#ifdef AUTO_DRIVE

noreturn void auto_control_task(void *pvParameters) {
    // init robot on boot
    // this is algo init NOT sensor init, for example, homing the arm, setting initial PID values, NOT setting up IR sensors

    set_drive_speed(0.0f);

    while (1) {
        shooter_off(&shooter); // Make sure shooter is off

        // wait till the start button is clicked
        xEventGroupWaitBits(master_event_group,
            GAME_START_PRESSED,
            pdTRUE,
            pdFALSE,
            portMAX_DELAY);

        set_lower_threshold_wall(700);
        xEventGroupClearBits(master_event_group, WALL_IR_STATE_HIGH | WALL_IR_STATE_LOW); // Reset wall state

        ESP_LOGI(TAG, "Auto control task started");

        /* <---------> START PET 1 <---------> */

        // Drive to door
        set_drive_speed(0.5f);
        xEventGroupWaitBits(master_event_group,
            WALL_IR_STATE_LOW,
            pdTRUE,
            pdFALSE,
            portMAX_DELAY);
        set_drive_speed(0.0f);

        // pet 2 wall threshold early
        set_lower_threshold_wall(2000);

        // Move arm to neutral position & sweep
        arm_direct_set_all(90, 110, 90, 180);
        vTaskDelay(pdMS_TO_TICKS(1000));
        arm_direct_set_base(0);
        vTaskDelay(pdMS_TO_TICKS(1000));

        arm_direct_set_base(0.0f);
        vTaskDelay(pdMS_TO_TICKS(1000));

        arm_direct_set_all(5, 88, 180, 180);
        vTaskDelay(pdMS_TO_TICKS(750));

        set_drive_speed(0.3f);
        xEventGroupClearBits(master_event_group, GAME_START_PRESSED); // Clear game start as debounce

        // Wait for the pet to trigger right IR
        xEventGroupClearBits(master_event_group, RIGHT_IR_STATE_LOW);
        set_lower_threshold_right(2500);
        xEventGroupWaitBits(
            master_event_group,
            RIGHT_IR_STATE_LOW,
            pdTRUE,
            pdFALSE,
            portMAX_DELAY); // Wait for left IR to go low
        set_drive_speed(0.0f);
        vTaskDelay(pdMS_TO_TICKS(500));

        // Sweep for pet 1 
        sweep_for_pet(
            &left_detection_ir,
            &right_detection_ir,
            0.0f,
            43.0f,
            64.2f,
            172.0f,
            180.0f,
            32.0f,
            130.0f,
            0.0f,
            1.0f,
            1000.0f,
            0.0f);

        ESP_LOGI(TAG, "Sweep for pet 1 complete");

        // Retract arm to neutral carrying poisition
        arm_direct_set_shoulder(90);
        arm_direct_set_elbow(50);
        vTaskDelay(pdMS_TO_TICKS(1000));
        arm_direct_set_base(180);
        vTaskDelay(pdMS_TO_TICKS(1000));
        set_drive_speed(0.6f);

        ESP_LOGI(TAG, "Moving up ramp");

        // Wait until ramp then drop off pet
        vTaskDelay(pdMS_TO_TICKS(3000));
        arm_direct_set_shoulder(25);
        arm_direct_set_elbow(130);
        vTaskDelay(pdMS_TO_TICKS(250));
        arm_direct_set_gripper(180);
        vTaskDelay(pdMS_TO_TICKS(500));

        /* <---------> START PET 2 <---------> */

        // Set to scan position
        arm_direct_set_all(165, 97, 164, 180);
        vTaskDelay(pdMS_TO_TICKS(500));

        // Sweep for window wall
        set_lower_threshold_left(1000);
        xEventGroupWaitBits(master_event_group,
            LEFT_IR_STATE_LOW,
            pdTRUE,
            pdFALSE,
            portMAX_DELAY);
        set_drive_speed(0.0f);
    
        set_lower_threshold_right(1500);
        set_upper_threshold_left(2500);
        set_lower_threshold_left(1500);
        set_upper_threshold_right(2500);
        xEventGroupClearBits(master_event_group, WALL_IR_STATE_HIGH | WALL_IR_STATE_LOW | LEFT_IR_STATE_HIGH | RIGHT_IR_STATE_HIGH); // Clear wall bits
        vTaskDelay(pdMS_TO_TICKS(1000));

        // Set arm to scan position
        arm_direct_set_base(165.0f);
        vTaskDelay(pdMS_TO_TICKS(500));
        set_drive_speed(0.3f); // SLOW AND STEADY

        // Sweep for window
        xEventGroupWaitBits(
            master_event_group,
            RIGHT_IR_STATE_HIGH,
            pdTRUE,
            pdFALSE,
            portMAX_DELAY); // Wait for left IR to go low
        set_drive_speed(0.0f);
        vTaskDelay(pdMS_TO_TICKS(1000));

        // // Rotate base
        // arm_direct_set_base(165.0f);
        // vTaskDelay(pdMS_TO_TICKS(1000));
        // // Intermediate arm value
        // arm_direct_set_shoulder(33.0f);
        // arm_direct_set_elbow(100.0f);
        // vTaskDelay(pdMS_TO_TICKS(1000));
        // // Reach out window
        // arm_direct_set_shoulder(1.0f);
        // arm_direct_set_elbow(82.0f);
        // vTaskDelay(pdMS_TO_TICKS(1000));
        // // Drop pet our window
        // arm_direct_set_gripper(180.0f);
        // vTaskDelay(pdMS_TO_TICKS(1000));
        // // Set arm to neutral position
        // arm_direct_set_shoulder(90.0f);
        // arm_direct_set_elbow(90.0f);
        // vTaskDelay(pdMS_TO_TICKS(1000));

        // SWEEP PET 2

        // TODO: adjust these ang;les
        sweep_for_pet(
            &left_detection_ir,
            &right_detection_ir,
            180.0f,
            145.0f,
            73.0f,
            158.0f,
            180.0f,
            30.0f,
            128.0f,
            0.0f,
            1.0f,
            800.0f,
            0.0f);

        vTaskDelay(pdMS_TO_TICKS(1000)); // TODO: first fuck up

        // Set to extension
        // arm_direct_set_base(160.0f);
        // vTaskDelay(pdMS_TO_TICKS(1000));
        // arm_direct_set_shoulder(31.0f);
        // arm_direct_set_elbow(156.0f);
        // vTaskDelay(pdMS_TO_TICKS(500));
        // arm_direct_set_gripper(0.0f);
        // vTaskDelay(pdMS_TO_TICKS(500));

        // Set arm to neutral position
        arm_direct_set_shoulder(90.0f);
        arm_direct_set_elbow(90.0f);
        vTaskDelay(pdMS_TO_TICKS(500));
        // Rotate base
        arm_direct_set_base(160.0f);
        vTaskDelay(pdMS_TO_TICKS(500));
        // Intermediate arm value
        arm_direct_set_shoulder(33.0f);
        arm_direct_set_elbow(100.0f);
        vTaskDelay(pdMS_TO_TICKS(500));
        // Reach out window
        arm_direct_set_shoulder(1.0f);
        arm_direct_set_elbow(82.0f);
        vTaskDelay(pdMS_TO_TICKS(500));
        // Drop pet our window
        arm_direct_set_gripper(180.0f);
        vTaskDelay(pdMS_TO_TICKS(500));

        // SHAKE!!
        arm_direct_set_base(170.0f);
        vTaskDelay(pdMS_TO_TICKS(200));
        arm_direct_set_base(150.0f);
        vTaskDelay(pdMS_TO_TICKS(200));
        arm_direct_set_base(170.0f);
        vTaskDelay(pdMS_TO_TICKS(200));
        arm_direct_set_base(150.0f);
        vTaskDelay(pdMS_TO_TICKS(200));
        arm_direct_set_base(170.0f);
        vTaskDelay(pdMS_TO_TICKS(200));
        arm_direct_set_base(150.0f);
        vTaskDelay(pdMS_TO_TICKS(200));
        arm_direct_set_base(170.0f);
        vTaskDelay(pdMS_TO_TICKS(200));
        arm_direct_set_base(150.0f);
        vTaskDelay(pdMS_TO_TICKS(1000));

        /* <---------> START PET 3 <---------> */

        // Continue to next pet & set sweep angle
        arm_direct_set_shoulder(90);
        arm_direct_set_elbow(90);
        vTaskDelay(pdMS_TO_TICKS(1000));
        arm_direct_set_base(180);
        vTaskDelay(pdMS_TO_TICKS(1000));
        arm_direct_set_all(180, 116, 115, 180);
        vTaskDelay(pdMS_TO_TICKS(1000));
        set_drive_speed(0.3f);

        // wait for the pet to trigger left IR
        xEventGroupClearBits(master_event_group, LEFT_IR_STATE_LOW);
        set_lower_threshold_left(1500);
        xEventGroupWaitBits(
            master_event_group,
            LEFT_IR_STATE_LOW,
            pdTRUE,
            pdFALSE,
            portMAX_DELAY); // Wait for left IR to go low

        set_drive_speed(0.0f);
        shooter_on(&shooter);

        // sweep for pet 3
        sweep_for_pet(
            &left_detection_ir,
            &right_detection_ir,
            180.0f,
            160.0f,
            116.0f,
            115.0f,
            180.0f,
            70.0f,
            110.0f,
            0.0f,
            2.5f,
            2000.0f,
            0.0f);

        // launch! (pet 3)
        arm_direct_set_shoulder(110); // launch angle NOTE: tuned by Jack
        arm_direct_set_elbow(20);
        vTaskDelay(pdMS_TO_TICKS(1000));
        arm_direct_set_base(90);
        vTaskDelay(pdMS_TO_TICKS(1000));

        vTaskSuspend(drive_task);

        // NOTE: might not need this for pet 2 ONLY
        basket_aiming(&drive_motors,
                    0.0f,
                    -0.2f,
                    10000,
                    10.0f);

        arm_direct_set_gripper(180.0f); // Open gripper
        vTaskDelay(pdMS_TO_TICKS(2500)); // Wait to launch

        // Resume line following with left of the line
        set_line_state(RIGHT_LINE_STATE); // Our logic is inverted here: right_on_line state = left of the line
        vTaskResume(drive_task);
        vTaskDelay(pdMS_TO_TICKS(1000));

        /* <---------> START PET 4 <---------> */

        // Setup to line follow & sweep
        arm_direct_set_base(180);
        vTaskDelay(pdMS_TO_TICKS(1000));
        arm_direct_set_all(180, 93, 115, 60);
        vTaskDelay(pdMS_TO_TICKS(1000));
        xEventGroupClearBits(master_event_group, LEFT_IR_STATE_LOW | RIGHT_IR_STATE_LOW);
        set_drive_speed(0.3f);

        // Wait till we see pet 4
        set_lower_threshold_right(2000);
        xEventGroupWaitBits(
            master_event_group,
            RIGHT_IR_STATE_LOW,
            pdTRUE,
            pdFALSE,
            portMAX_DELAY); // Wait for left IR to go low

        // stop and sweep
        set_drive_speed(0.0f);
        sweep_for_pet(
            &left_detection_ir,
            &right_detection_ir,
            160.0f,
            180.0f,
            93.0f,
            115.0f,
            0.0f,
            40.0f,
            90.0f,
            0.0f,
            1.0f,
            2000.0f,
            2.5f);

        // Make claw open slightly, move forward more, then close again
        arm_direct_set_gripper(130);
        vTaskDelay(pdMS_TO_TICKS(500));
        arm_direct_set_shoulder(30);
        arm_direct_set_elbow(100);
        vTaskDelay(pdMS_TO_TICKS(500));
        arm_direct_set_gripper(0);
        vTaskDelay(pdMS_TO_TICKS(1000));

        // launch! (pet 4)
        arm_direct_set_shoulder(110); // Launch angle
        arm_direct_set_elbow(20);
        vTaskDelay(pdMS_TO_TICKS(1000));
        arm_direct_set_base(90);
        vTaskDelay(pdMS_TO_TICKS(1000));

        vTaskSuspend(drive_task);

        basket_aiming(&drive_motors,
                    0.0f,
                    -0.2f,
                    10000,
                    10.0f);

        arm_direct_set_gripper(180.0f); // Open gripper
        vTaskDelay(pdMS_TO_TICKS(2500)); // Wait to launch

        // Reume line following left of the line
        set_line_state(RIGHT_LINE_STATE); // Our logic is inverted here: right_on_line state = left of the line
        vTaskResume(drive_task);
        vTaskDelay(pdMS_TO_TICKS(3000)); // Wait to find line

        /* <---------> START PET 5 <---------> */

        // Sweep for pet 5
        arm_direct_set_base(180);
        vTaskDelay(pdMS_TO_TICKS(1000));
        arm_direct_set_all(180, 40, 160, 180);
        vTaskDelay(pdMS_TO_TICKS(1000));
        set_drive_speed(0.3f);

        set_lower_threshold_left(2000);
        xEventGroupClearBits(master_event_group, LEFT_IR_STATE_LOW | RIGHT_IR_STATE_LOW);
        xEventGroupWaitBits(
            master_event_group,
            LEFT_IR_STATE_LOW,
            pdTRUE,
            pdFALSE,
            portMAX_DELAY); // Wait for left or right IR to go

        set_drive_speed(0.0f);

        sweep_for_pet(
            &left_detection_ir,
            &right_detection_ir,
            180.0f,
            150.0f,
            38.0f,
            180.0f,
            180.0f,
            24.0f,
            128.0f,
            0.0f,
            2.5f,
            1200.0f,
            0.0f);

         // launch! (pet 5)
        arm_direct_set_shoulder(110); // launch angle
        arm_direct_set_elbow(20);
        vTaskDelay(pdMS_TO_TICKS(1000));
        arm_direct_set_base(90);
        vTaskDelay(pdMS_TO_TICKS(1000));

        vTaskSuspend(drive_task);

        basket_aiming(&drive_motors,
                    -0.2f, // Move backwards slightly to avoid rubble
                    -0.2f,
                    10000,
                    10.0f);

        arm_direct_set_gripper(180.0f); // Open gripper
        vTaskDelay(pdMS_TO_TICKS(2500)); // Wait to launch

        // Reume line following left of the line
        set_line_state(RIGHT_LINE_STATE); // Our logic is inverted here: right_on_line state = left of the line
        vTaskResume(drive_task);
        vTaskDelay(pdMS_TO_TICKS(3000)); // Wait to find line TODO: tune for each pet

        /* <---------> START PET 6 <---------> */

        // move are to other side and sweep for pet 6
        arm_direct_set_base(0);
        vTaskDelay(pdMS_TO_TICKS(1000));
        arm_direct_set_all(0, 58, 150, 180);
        vTaskDelay(pdMS_TO_TICKS(1000));

        xEventGroupClearBits(master_event_group, LEFT_IR_STATE_LOW | RIGHT_IR_STATE_LOW);

        set_drive_speed(0.4f);

        xEventGroupWaitBits(
            master_event_group,
            RIGHT_IR_STATE_LOW,
            pdTRUE,
            pdFALSE,
            portMAX_DELAY);

        set_drive_speed(0.0f);

        sweep_for_pet(
            &left_detection_ir,
            &right_detection_ir,
            0.0f,
            30.0f,
            58.0f,
            150.0f,
            180.0f,
            24.0f,
            128.0f,
            0.0f,
            2.5f,
            1200.0f,
            0.0f);

        // stow pet 6 for debris crossing
        arm_direct_set_shoulder(130);
        arm_direct_set_elbow(40);
        vTaskDelay(pdMS_TO_TICKS(1000));
        arm_direct_set_base(90);
        vTaskDelay(pdMS_TO_TICKS(1000));

        // stop line following
        vTaskSuspend(drive_task);

        // Cross debris
        set_motor_control(&drive_motors, 0.8f, 0.04f);
        vTaskDelay(pdMS_TO_TICKS(2000));
        set_motor_control(&drive_motors, 0.0f, 0.0f);

        // Aim
        basket_aiming(&drive_motors,
                    0.0f,
                    -0.2f,
                    10000,
                    10.0f);

        // Launch pet 6
        arm_direct_set_gripper(180.0f); // Open gripper
        vTaskDelay(pdMS_TO_TICKS(2500)); // Wait to launch

        /* <---------> START PET 7 <---------> */

        // Reume line following left of the line
        set_line_state(RIGHT_LINE_STATE); // Our logic is inverted here: right_on_line state = left of the line
        vTaskResume(drive_task);
        vTaskDelay(pdMS_TO_TICKS(3000)); // Wait to find line TODO: tune for each pet

        // set arm to sweep for pet 7
        arm_direct_set_base(180);
        vTaskDelay(pdMS_TO_TICKS(1000));
        arm_direct_set_all(180, 70, 161, 180);
        vTaskDelay(pdMS_TO_TICKS(1000));

        xEventGroupClearBits(master_event_group, LEFT_IR_STATE_LOW | RIGHT_IR_STATE_LOW);
        
        // stop line following
        vTaskSuspend(drive_task);
        
        set_drive_speed(-0.3f); // DRIVE BACKWARDS AND SWEEP

        xEventGroupWaitBits(
            master_event_group,
            LEFT_IR_STATE_LOW,
            pdTRUE,
            pdFALSE,
            portMAX_DELAY);

        set_drive_speed(0.0f);

        vTaskDelay(pdMS_TO_TICKS(1000));

        // sweep for pet 7
        sweep_for_pet(
            &left_detection_ir,
            &right_detection_ir,
            180.0f,
            150.0f,
            70.0f,
            161.0f,
            180.0f,
            0.0f,
            111.0f,
            0.0f,
            2.0f,
            1400.0f,
            0.0f);

        // stow pet 7
        arm_direct_set_shoulder(110); // Launch angle
        arm_direct_set_elbow(20);
        vTaskDelay(pdMS_TO_TICKS(1000));
        arm_direct_set_base(90);
        vTaskDelay(pdMS_TO_TICKS(1000));

        vTaskSuspend(drive_task);

        basket_aiming(&drive_motors,
                    0.0f, // MIGHT WANT TO BACKUP WHILE WE AIM HERE
                    -0.2f,
                    10000,
                    10.0f);

        arm_direct_set_gripper(180.0f); // Open gripper
        set_drive_speed(0.0f);
        vTaskDelay(pdMS_TO_TICKS(10000)); // Wait to launch AND BIG ASS DELAY BECAUSE FINAL PET!!!!!
    }
}

#endif

#endif
