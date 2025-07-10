#ifndef POT_H
#define POT_H

#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    gpio_num_t gpio_pin;
    adc_unit_t adc_unit;
    adc_channel_t adc_channel;
    uint32_t max_angle_degrees;  // 260 for the normal pots
} pot_config_t;

typedef struct {
    pot_config_t config;
    bool initialized;
    adc_oneshot_unit_handle_t adc_handle;
    SemaphoreHandle_t mutex;
} pot_handle_t;

esp_err_t pot_init(pot_handle_t *handle, const pot_config_t *config);

esp_err_t pot_deinit(pot_handle_t *handle);

float pot_get_angle_degrees(pot_handle_t *handle);

uint32_t pot_get_raw_value(pot_handle_t *handle);


#endif // POT_H