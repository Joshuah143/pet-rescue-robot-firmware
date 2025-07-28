#include "mg90s_servos.h"
#include "esp_check.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include <inttypes.h>
#include <stdlib.h>

// Trigger code commented out for now

static const char *TAG = "mg90s_servo";
// static QueueHandle_t gpio_evt_queue = NULL;

static uint32_t us_to_duty(const mg90s_handle_t *s, uint16_t us) {
    const uint32_t period_us = 1000000UL / MG90S_PWM_FREQ_HZ; // 20 000
    return (us * MG90S_MAX_DUTY) / period_us;                 // scale
}

// static void IRAM_ATTR trigger_isr_handler(void *arg) {
//     mg90s_handle_t *handle = (mg90s_handle_t *)arg;
//     xQueueSendFromISR(gpio_evt_queue, &handle, NULL);
// }

// static void trigger_task(void *arg) {
//     mg90s_handle_t *handle;
//     for (;;) {
//         if (xQueueReceive(gpio_evt_queue, &handle, portMAX_DELAY)) {
//             ESP_LOGI(TAG, "GPIO[%d] intr, val: %d", (int)(handle->cfg.gpio_trig_num),
//                 gpio_get_level(handle->cfg.gpio_trig_num));
//
//             mg90s_set_angle(handle, 180);
//             vTaskDelay(pdMS_TO_TICKS(2000));
//             mg90s_set_angle(handle, 0);
//             xQueueReset(gpio_evt_queue);
//         }
//     }
// }

/* API */

esp_err_t mg90s_init(const mg90s_config_t *cfg, mg90s_handle_t *handle) {
    ESP_RETURN_ON_FALSE(cfg && handle, ESP_ERR_INVALID_ARG, TAG, "bad arg");

    /* LEDC timer (shared OK; multiple servos = same freq/res) */
    ledc_timer_config_t tcfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = MG90S_PWM_RES_BITS,
        .timer_num = cfg->timer,
        .freq_hz = MG90S_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&tcfg), TAG, "timer");

    /* LEDC channel */
    ledc_channel_config_t ccfg = {
        .gpio_num = cfg->gpio_num,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = cfg->channel,
        .timer_sel = cfg->timer,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&ccfg), TAG, "channel");

    handle->cfg = *cfg;
    handle->position_deg = 0; // Initialize at 0 degrees

    /* Set up interrupt handling if trigger pin specified */
    if (handle->cfg.gpio_trig_num != GPIO_NUM_MAX) {
        gpio_config_t io_conf = {
            .intr_type = GPIO_INTR_POSEDGE,
            .mode = GPIO_MODE_INPUT,
            .pin_bit_mask = 1ULL << handle->cfg.gpio_trig_num,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .pull_up_en = GPIO_PULLUP_ENABLE,
        };
        gpio_config(&io_conf);


        // create a queue to handle gpio event from isr (only create once)
        // if (gpio_evt_queue == NULL) {
        //     gpio_evt_queue = xQueueCreate(10, sizeof(uint32_t));
        // }
        // start gpio task
        // xTaskCreate(trigger_task, "gpio_task", 2048, NULL, 10, NULL);
        // install gpio isr service
        // gpio_install_isr_service(ESP_INTR_FLAG_DEFAULT); CALLED IN MAIN FILE!!!
        // hook isr handler for specific gpio pin
        // gpio_isr_handler_add(handle->cfg.gpio_trig_num, trigger_isr_handler, (void *)handle);
    }

    ESP_LOGI(TAG, "Initializing MG90S Servos 4");


    return mg90s_set_angle(handle, 0.0f);
}

esp_err_t mg90s_set_angle(mg90s_handle_t *h, float deg) {
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "handle");

    if (deg < 0)
        deg = 0;
    if (deg > MAX_DEG)
        deg = MAX_DEG;
    h->position_deg = deg;

    uint16_t us = MIN_US + (uint32_t)((MAX_US - MIN_US) * (deg / MAX_DEG));

    // ESP_LOGI(TAG, "max_deg=%u  target_deg=%.1f", MAX_DEG, deg);

    return mg90s_set_pulse_us(h, us);
}

esp_err_t mg90s_set_pulse_us(mg90s_handle_t *h, uint16_t us) {
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "handle");
    uint32_t duty = us_to_duty(h, us);
    ESP_RETURN_ON_ERROR(ledc_set_duty(LEDC_LOW_SPEED_MODE, h->cfg.channel, duty), TAG, "set duty");

    // ESP_LOGI(TAG, "Duty: %" PRIu32, duty);

    return ledc_update_duty(LEDC_LOW_SPEED_MODE, h->cfg.channel);
}
