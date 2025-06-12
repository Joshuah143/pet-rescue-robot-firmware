//
// Created by Joshua Himmens on 2025-06-12.
//

#include "blinky.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"

void _Noreturn blinky_task(void *param) {
    uint8_t pin = *(uint8_t*)param;
    
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << pin),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);
    
    while (1) {
        gpio_set_level(pin, 1);
        vTaskDelay(pdMS_TO_TICKS(500));
        gpio_set_level(pin, 0);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void init_blinky_task(const uint8_t pin_number) {
    static uint8_t pin_storage;
    pin_storage = pin_number;
    
    xTaskCreatePinnedToCore(
        blinky_task,
        "blinky_task",
        configMINIMAL_STACK_SIZE * 2, // increased stack size for blinky task, caused overflow with min
        &pin_storage,
        tskIDLE_PRIORITY + 1,
        NULL,
        1
    );
}
