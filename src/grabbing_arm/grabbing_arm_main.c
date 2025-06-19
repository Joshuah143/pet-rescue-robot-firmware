//
// Created by Joshua Himmens on 2025-06-12.
//
#ifdef GRABBING_ARM

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

const char *TAG = "main";

// cppcheck-suppress unusedFunction
void app_main(void) { 
    ESP_LOGI(TAG, "Hello World");
}

#endif
