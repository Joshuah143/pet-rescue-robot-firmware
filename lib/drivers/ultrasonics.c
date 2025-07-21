#include "ultrasonics.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rom/ets_sys.h"

#define TRIGGER_PULSE_US 10
#define TIMEOUT_US 25000 // 25ms timeout corresponds to ~4.3m.
#define SOUND_SPEED_CM_PER_US 0.0340f

static const char *TAG = "ultrasonic";

esp_err_t ultrasonic_init(ultrasonic_cfg_t *cfg, ultrasonic_handle_t *h) {
    ESP_RETURN_ON_FALSE(cfg != NULL && h != NULL, ESP_ERR_INVALID_ARG, TAG, "null pointer");

    h->cfg = *cfg;
    h->dist = -1.0f;

    /* Configure GPIOs */
    gpio_config_t gpio_cfg = {.intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = 1ULL << cfg->gpio_out,
        .pull_down_en = 0,
        .pull_up_en = 0};
    ESP_RETURN_ON_ERROR(gpio_config(&gpio_cfg), TAG, "config trigger pin");

    gpio_cfg.pin_bit_mask = 1ULL << cfg->gpio_in;
    gpio_cfg.mode = GPIO_MODE_INPUT;
    ESP_RETURN_ON_ERROR(gpio_config(&gpio_cfg), TAG, "config echo pin");

    gpio_set_level(cfg->gpio_out, 0);

    /* Set trigger pin low initially */
    return ESP_OK;
}

float ultrasonic_get_dist(ultrasonic_handle_t *h) {
    if (h == NULL)
        return -1.0f;

    /* Send 10us trigger pulse */
    gpio_set_level(h->cfg.gpio_out, 1);
    ets_delay_us(TRIGGER_PULSE_US);
    gpio_set_level(h->cfg.gpio_out, 0);

    /* Wait for echo */
    int64_t start = esp_timer_get_time();
    while (!gpio_get_level(h->cfg.gpio_in)) {
        if (esp_timer_get_time() - start > TIMEOUT_US)
            return -1.0f; // Timeout waiting for echo to go high
    }

    int64_t echo_start = esp_timer_get_time();

    /* Wait for echo to go low */
    while (gpio_get_level(h->cfg.gpio_in)) {
        if (esp_timer_get_time() - echo_start > TIMEOUT_US)
            return -1.0f; // Timeout waiting for echo to go low
    }

    int64_t echo_end = esp_timer_get_time();
    float pulse = (float)(echo_end - echo_start); // in us

    /* Calculate distance in cm */
    h->dist = SOUND_SPEED_CM_PER_US * pulse / 2.0f;
    return h->dist;
}