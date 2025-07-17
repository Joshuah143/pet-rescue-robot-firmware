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
#include "ultrasonics.h"

const char *TAG = "main";

void app_main(void) 
{
    init_blinky_task(GPIO_NUM_2);

    ultrasonic_cfg_t cfg = {
        .gpio_out = GPIO_NUM_21,
        .gpio_in = GPIO_NUM_20
    };
    ultrasonic_handle_t handle;
    ultrasonic_init(&cfg, &handle);

    for (;;) 
    {
        float dist = ultrasonic_get_dist(&handle);
        ESP_LOGI(TAG, "Distance: %.3f", dist);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

#endif
