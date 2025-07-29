#ifdef GRABBING_ARM

#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "adc_manager.h"
#include "arm_control.h"
#include "blinky.h"
#include "cJSON.h"
#include "cont_servos.h"
#include "drive_system.h"
#include "encoder.h"
#include "h_bridge.h"
#include "irs.h"
#include "mg90s_servos.h"
#include "pid.h"
#include "pot.h"
// #include "serial_protocol.h"
#include "stdnoreturn.h"
// #include "lib/serial_comm/include/serial_protocol.h"
#include "sweep.h"
#include "uart_rx.h"

#define BLINKY_PIN 2

const char *TAG = "main_drive_train";

mg90s_config_t m1_conf = {
    .gpio_num = GPIO_NUM_35,
    .channel = LEDC_CHANNEL_0,
    .timer = LEDC_TIMER_0
};
mg90s_handle_t m1_h;

mg90s_config_t m2_conf = {
    .gpio_num = GPIO_NUM_7,
    .channel = LEDC_CHANNEL_0,
    .timer = LEDC_TIMER_0
};
mg90s_handle_t m2_h;

mg90s_config_t m3_conf = {
    .gpio_num = GPIO_NUM_8,
    .channel = LEDC_CHANNEL_0,
    .timer = LEDC_TIMER_0
};
mg90s_handle_t m3_h;

void app_main(void) {
    init_blinky_task(BLINKY_PIN);
    uart_rx_init();
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

#endif // GRABBING_ARM
