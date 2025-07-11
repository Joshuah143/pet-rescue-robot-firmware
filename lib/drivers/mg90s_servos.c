#include "mg90s_servos.h"
#include "esp_check.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdlib.h>
#include <inttypes.h>`

#define TAG "mg90s_servo"

/* Internal helpers */
static inline uint32_t us_to_duty(const mg90s_handle_t *s, uint16_t us)
{
    const uint32_t period_us = 1000000UL / MG90S_PWM_FREQ_HZ; // 20 000
    return (us * MG90S_MAX_DUTY) / period_us;                 // scale
}

/* Interrupt Handler */

static void IRAM_ATTR mg90s_isr(void *arg)
{
    mg90s_handle_t *handle = (mg90s_handle_t *)arg;
    if (handle == NULL) {
        return; // Invalid handle
    }

    BaseType_t xHigherPriorityTaskWoken = pdFALSE; // this task will never unblock another 

    /* Insert GPIO specific handing */
    if(handle->cfg.gpio_num == CLAW_TRIGGER_PIN){
        mg90s_set_angle(&handle, 180);
    }

}

/* API */

esp_err_t mg90s_init(const mg90s_config_t *cfg, mg90s_handle_t *handle)
{
    ESP_RETURN_ON_FALSE(cfg && handle, ESP_ERR_INVALID_ARG, TAG, "bad arg");

    /* LEDC timer (shared OK; multiple servos = same freq/res) */
    ledc_timer_config_t tcfg = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .duty_resolution  = MG90S_PWM_RES_BITS,
        .timer_num        = cfg->timer,
        .freq_hz          = MG90S_PWM_FREQ_HZ,
        .clk_cfg          = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&tcfg), TAG, "timer");

    /* LEDC channel */
    ledc_channel_config_t ccfg = {
        .gpio_num   = cfg->gpio_num,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = cfg->channel,
        .timer_sel  = cfg->timer,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&ccfg), TAG, "channel");

    handle->cfg = *cfg;
    handle->position_deg = 0; // Initialize at 0 degrees

    return mg90s_set_angle(&handle, 0.0f);
}

esp_err_t mg90s_set_angle(mg90s_handle_t *h, float deg)
{
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "handle");

    if (deg < 0) deg = 0;
    if (deg > MAX_DEG) deg = MAX_DEG;
    h->position_deg = deg;

    uint16_t us = MIN_US +
                  (uint32_t)( (MAX_US - MIN_US) * (deg / MAX_DEG) );

    ESP_LOGI(TAG, "max_deg=%u  target_deg=%.1f", MAX_DEG, deg);

    return mg90s_set_pulse_us(&h, us);
}

esp_err_t mg90s_set_pulse_us(mg90s_handle_t *h, uint16_t us)
{
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "handle");
    uint32_t duty = us_to_duty(&h, us);
    ESP_RETURN_ON_ERROR(
        ledc_set_duty(LEDC_LOW_SPEED_MODE, h->cfg.channel, duty),
        TAG, "set duty");
    
    ESP_LOGI(TAG, "Duty: %" PRIu32, duty);

    return ledc_update_duty(LEDC_LOW_SPEED_MODE, h->cfg.channel);

}
