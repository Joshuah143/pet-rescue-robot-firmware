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
#include "irs.h"

const char *TAG = "main";

void app_main(void) 
{
    init_blinky_task(GPIO_NUM_2);
    
    mg90s_config_t arm_cfg = {
        .gpio_num = GPIO_NUM_32,
        .channel = LEDC_CHANNEL_0,
        .timer = LEDC_TIMER_0,
        .gpio_trig_num = GPIO_NUM_15
    };
    mg90s_handle_t arm_h;
    mg90s_init(&arm_cfg, &arm_h);

    for (;;) 
    {
        
    }
}

#endif
