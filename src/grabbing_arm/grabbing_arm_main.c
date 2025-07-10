//
// Created by Joshua Himmens on 2025-06-12.
//
#ifdef GRABBING_ARM

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "inttypes.h"
#include "driver/ledc.h"

#include "blinky.h"
#include "mg90s_servos.h"

const char *TAG = "main";

#define BLINKY_PIN 2

uint32_t position_0_us = 1500U;
uint32_t position_pos_90_us = 2000U;
uint32_t position_neg_90_us = 1000U;

void app_main(void) {

    ESP_LOGI(TAG, "Starting Grabbing Arm");

    init_blinky_task(BLINKY_PIN);

    static const mg90s_servo_config_t servo_cfg = {
        .gpio_num = GPIO_NUM_32,
        .channel  = LEDC_CHANNEL_0,
        .timer    = LEDC_TIMER_0,
        .min_us   = 500,
        .max_us   = 2500,
        .max_deg  = 180,
    };

    mg90s_handle_t servo;
    ESP_ERROR_CHECK(mg90s_create(&servo_cfg, &servo));

    while (1) {
        ESP_LOGI(TAG, "Heartbeat");

        mg90s_set_angle(servo, 0);
        vTaskDelay(pdMS_TO_TICKS(1000));
        mg90s_set_angle(servo, 90);
        vTaskDelay(pdMS_TO_TICKS(1000));
        mg90s_set_angle(servo, 180);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

#endif
