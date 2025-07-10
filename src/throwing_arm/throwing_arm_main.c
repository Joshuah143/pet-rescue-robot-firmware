//
// Created by Joshua Himmens on 2025-06-12.
//
#ifdef THROWING_ARM

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "blinky.h"
#include "encoder.h"
#include "pot.h"
#include <inttypes.h>

const char *TAG = "main";
#define BLINKY_PIN 2

// cppcheck-suppress unusedFunction
void app_main(void) {
    init_blinky_task(BLINKY_PIN);
    ESP_LOGI(TAG, "About to initialize encoder");
    encoder_config_t encoder_config = {
        .pin_a = GPIO_NUM_9,
        .pin_b = GPIO_NUM_10,
        .counts_per_rotation = 24 // Example value, adjust as needed
    };
    static encoder_handle_t encoder_handle;
    encoder_init(&encoder_handle, &encoder_config);
    
    // Initialize potentiometer on GPIO13
    ESP_LOGI(TAG, "About to initialize potentiometer");
    pot_config_t pot_config = {
        .gpio_pin = GPIO_NUM_13,
        .adc_unit = ADC_UNIT_2,
        .adc_channel = ADC_CHANNEL_4, 
        .max_angle_degrees = 260       // Assuming 270° pot
    };
    static pot_handle_t pot_handle;
    esp_err_t pot_init_result = pot_init(&pot_handle, &pot_config);
    if (pot_init_result != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize potentiometer: %s", esp_err_to_name(pot_init_result));
        return; // Exit app_main if initialization fails
    }
    // Keep app_main running and monitor sensors
    uint32_t last_count = 0;
    uint32_t loop_count = 0;
    while (1) {
        // Check encoder
        uint32_t current_count = encoder_get_interrupt_count(&encoder_handle);
        if (current_count != last_count) {
            encoder_state_t state = encoder_get_state(&encoder_handle);
            ESP_LOGI(TAG, "Encoder interrupts: %lu, state: %d, position: %ld, invalid: %lu", 
                     current_count, state, encoder_get_position_degrees(&encoder_handle), encoder_handle.invalid_transitions);
            last_count = current_count;
        }
        
        if (loop_count % 10 == 0) {
            float angle = pot_get_angle_degrees(&pot_handle);
            uint32_t raw = pot_get_raw_value(&pot_handle);
            ESP_LOGI(TAG, "Pot: angle=%.1f°, raw=%lu", 
                     angle, raw);
        }
        
        loop_count++;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

#endif
