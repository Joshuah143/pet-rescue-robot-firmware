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

static const mg90s_servo_config_t claw_servo_cfg = {
        .gpio_num = GPIO_NUM_32,
        .channel  = LEDC_CHANNEL_0,
        .timer    = LEDC_TIMER_0,
        .max_us = 2400,
        .min_us = 400,
        .max_deg = 180
    };
mg90s_handle_t claw_servo;

static void IRAM_ATTR gpio_isr(void *arg)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    gpio_num_t pin = (gpio_num_t) arg;
    if(pin = CLAW_TRIGGER_PIN){
        mg90s_set_angle(claw_servo, 180);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void app_main(void) {

    ESP_LOGI(TAG, "Starting Grabbing Arm");

    init_blinky_task(BLINKY_PIN);

    ESP_ERROR_CHECK(mg90s_create(&claw_servo_cfg, &claw_servo));

    gpio_config_t claw_trigger = {
        .pin_bit_mask  = 1ULL << CLAW_TRIGGER_PIN,
        .mode          = GPIO_MODE_INPUT,
        .pull_up_en    = GPIO_PULLUP_ENABLE,
        .pull_down_en  = GPIO_PULLDOWN_DISABLE,
        .intr_type     = GPIO_INTR_DISABLE
    };
    gpio_config(&claw_trigger);

    gpio_install_isr_service(0);
    gpio_isr_handler_add(CLAW_TRIGGER_PIN, gpio_isr, (void*) CLAW_TRIGGER_PIN);

    while (1) {

        int level = gpio_get_level(GPIO_NUM_15);
        ESP_LOGI(TAG, "GPIO 15 = %d", level);

        if(level == 1){
            mg90s_set_angle(claw_servo, 180);
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
        vTaskDelay(pdMS_TO_TICKS(500));
        mg90s_set_angle(claw_servo, 0);
    }
}

#endif
