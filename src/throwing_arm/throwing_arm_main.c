//
// Created by Joshua Himmens on 2025-06-12.
//
#ifdef THROWING_ARM

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "blinky.h"
#include "encoder.h"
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
    
    // Keep app_main running and monitor encoder
    uint32_t last_count = 0;
    while (1) {
        uint32_t current_count = encoder_get_interrupt_count(&encoder_handle);
        if (current_count != last_count) {
            encoder_state_t state = encoder_get_state(&encoder_handle);
            ESP_LOGI(TAG, "Encoder interrupts: %lu, state: %d, position: %ld, invalid: %lu", 
                     current_count, state, encoder_get_position_degrees(&encoder_handle), encoder_handle.invalid_transitions);
            last_count = current_count;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

#endif
