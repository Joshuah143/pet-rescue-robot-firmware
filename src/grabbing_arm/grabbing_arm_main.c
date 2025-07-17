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
    
    ir_sensor_t cfg = {
        .adc_unit = ADC_UNIT_2,
        .analog_ch = ADC1_CHANNEL_3,
        .width = ADC_WIDTH_BIT_12,
        .atten = ADC_ATTEN_DB_11,
    };
    ir_sensor_init(&cfg);

    for (;;) 
    {
        float x = (float)ir_sensor_get_mv(&cfg);
        ESP_LOGI(TAG, "mv: %f", x);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

#endif
