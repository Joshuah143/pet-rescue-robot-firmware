#include "basket_aiming.h"
#include "esp_timer.h"
#include <math.h>

#include "basket_aiming.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "h_bridge.h"

static const char *TAG = "aim basket";
static gpio_num_t s_beacon_pin = GPIO_NUM_34;

esp_err_t basket_aiming_init() {
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << s_beacon_pin),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    return gpio_config(&io);
}

/* Helper to read beacon GPIO */
bool beacon_is_high(void)
{
    if (s_beacon_pin == GPIO_NUM_NC) return false;
    return gpio_get_level(s_beacon_pin) == 1;
}

esp_err_t basket_aiming(h_bridge_handle_t *d,
                            float drive_speed,
                            float turn_direction,
                            uint32_t timeout_ms,
                            float debounce_ms)
{
    // Start the motion
    set_motor_control(d, drive_speed, turn_direction);
    ESP_LOGI(TAG, "Starting basket aiming with speed %.2f and direction %.2f", drive_speed, turn_direction);

    int64_t t0_us = esp_timer_get_time();
    int64_t high_since_us = -1;

    const TickType_t poll_delay = pdMS_TO_TICKS(100);
    while (true) {
        bool high = beacon_is_high();
        int64_t now_us = esp_timer_get_time();

        if (high) {
            if (high_since_us < 0) high_since_us = now_us;
            int64_t held_ms = (now_us - high_since_us) / 1000;
            if (held_ms >= (int64_t)debounce_ms) {
                set_motor_control(d, 0, 0);
                // ESP_LOGI(TAG, "Beacon detected (debounced %u ms).", debounce_ms);
                return ESP_OK;
            }
        } else {
            high_since_us = -1;  // reset debounce window
        }

        int64_t elapsed_ms = (now_us - t0_us) / 1000;
        if (elapsed_ms >= (int64_t)timeout_ms) {
            set_motor_control(d, 0, 0);
            // ESP_LOGI(TAG, "Timed out after %u ms without detecting beacon.", timeout_ms);
            return ESP_ERR_TIMEOUT;
        }

        vTaskDelay(poll_delay);
    }
}