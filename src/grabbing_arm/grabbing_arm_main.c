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

/* Interrupt handling START */

// #define ESP_INTR_FLAG_DEFAULT 0

// static QueueHandle_t gpio_evt_queue = NULL;

// static void IRAM_ATTR gpio_isr_handler(void *arg)
// {
//     uint32_t gpio_num = (uint32_t) arg;
//     xQueueSendFromISR(gpio_evt_queue, &gpio_num, NULL);
// }

// static void gpio_task(void *arg)
// {
//     uint32_t io_num;
//     for (;;) 
//     {
//         if (xQueueReceive(gpio_evt_queue, &io_num, portMAX_DELAY))
//         {
//             ESP_LOGI(TAG, "GPIO[%"PRIu32"] intr, val: %d\n", io_num, gpio_get_level(io_num));
//         }
//     }
// }

/* Interrupt handling END */

void app_main(void) {

    /* Interrupt handling START */

    // gpio_config_t io_conf = {
    //     .intr_type = GPIO_INTR_POSEDGE,
    //     .mode = GPIO_MODE_INPUT,
    //     .pin_bit_mask = 1ULL << CLAW_TRIGGER_PIN,
    //     .pull_down_en = GPIO_PULLDOWN_DISABLE,
    //     .pull_up_en = GPIO_PULLUP_ENABLE,
    // };
    // gpio_config(&io_conf);

    // //create a queue to handle gpio event from isr
    // gpio_evt_queue = xQueueCreate(10, sizeof(uint32_t)); 
    // //start gpio task
    // xTaskCreate(gpio_task, "gpio_task", 2048, NULL, 10, NULL);
    // //install gpio isr service
    // gpio_install_isr_service(ESP_INTR_FLAG_DEFAULT);
    // //hook isr handler for specific gpio pin
    // gpio_isr_handler_add(CLAW_TRIGGER_PIN, gpio_isr_handler, (void*) CLAW_TRIGGER_PIN);

    /* Interrupt handling END */

    mg90s_config_t claw_config = {
        .gpio_num = GPIO_NUM_32,
        .gpio_trig_num = GPIO_NUM_15,
        .channel = LEDC_CHANNEL_0,
        .timer = LEDC_TIMER_0
    };
    mg90s_handle_t claw_handle;
    mg90s_init(&claw_config, &claw_handle);

    init_blinky_task(BLINKY_PIN);

    for (;;) {

        int level = gpio_get_level(GPIO_NUM_15);
        ESP_LOGI(TAG, "GPIO 15 = %d", level);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

#endif
