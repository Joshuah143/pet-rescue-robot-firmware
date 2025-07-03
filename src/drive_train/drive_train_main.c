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

#define BLINKY_PIN 2

const char *TAG = "main_drive_train";

// cppcheck-suppress unusedFunction
void app_main(void) {
    init_blinky_task(BLINKY_PIN);

    // Example H-bridge usage
    h_bridge_handle_t drive_motors;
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
        .pwm_rise_time = 0.000f, // 100µs rise time compensation
        .ledc_timer_number = LEDC_TIMER_0};

    ESP_LOGI(TAG, "About to initialize H-bridge");
    
    esp_err_t ret = h_bridge_init(&drive_motors, &config);

    vTaskDelay(pdMS_TO_TICKS(1000)); // Delay to get logs outputting

    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Drive motors initialized");
        set_motor_control(&drive_motors, 1.0f, 0); // Commented out for now
    } else {
        ESP_LOGE(TAG, "Failed to initialize drive motors: %s", esp_err_to_name(ret));
    }

    ESP_LOGI(TAG, "Drive train example running");

    // Example line following IR usage
     const ir_sensor_t line_follow_1_ir = {
        .name         = "line_follow_1",            /* tag that appears in the log   */
        .adc_unit     = ADC_UNIT_2,               /* because GPIO25 lives on ADC2  */
        .analog_ch    = ADC2_CHANNEL_8,           /* GPIO25 -> CH8                 */
        .width        = ADC_WIDTH_BIT_12,         /* 0-4095                        */
        .atten        = ADC_ATTEN_DB_11,          /* full 0-3.3 V scale            */
        .sample_ms    = 100,                      /* print every 100 ms            */
        .core         = 1,                         /* run the task on core 1        */
        .v_black_mv = 2743,
        .v_white_mv = 304
    };

    const ir_sensor_t line_follow_2_ir = {
        .name         = "line_follow_2",            /* tag that appears in the log   */
        .adc_unit     = ADC_UNIT_2,               /* because GPIO25 lives on ADC2  */
        .analog_ch    = ADC2_CHANNEL_9,           /* GPIO25 -> CH8                 */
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
