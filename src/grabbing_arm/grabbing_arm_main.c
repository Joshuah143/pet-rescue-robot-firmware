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
#include "cont_servos.h"

const char *TAG = "main";

#define BLINKY_PIN 2

uint32_t position_0_us = 1500U;
uint32_t position_pos_90_us = 2000U;
uint32_t position_neg_90_us = 1000U;

void app_main(void) {

    ESP_LOGI(TAG, "Starting Grabbing Arm");

    init_blinky_task(BLINKY_PIN);

    static const cont_servo_config_t cont_servo_cfg = {
        .gpio_num = GPIO_NUM_32,
        .channel  = LEDC_CHANNEL_0,
        .timer    = LEDC_TIMER_0,
    };

    cont_servo_handle_t cont_servo;
    ESP_ERROR_CHECK(cont_servo_init(&cont_servo_cfg, &cont_servo));

    while (1) {
        ESP_LOGI(TAG, "Heartbeat");

        vTaskDelay(pdMS_TO_TICKS(1000));
        cont_servo_set_CW(cont_servo);
        vTaskDelay(pdMS_TO_TICKS(1000));
        cont_servo_set_CCW(cont_servo);
        vTaskDelay(pdMS_TO_TICKS(1000));
        cont_servo_set_stop(cont_servo);
    }
}

#endif
