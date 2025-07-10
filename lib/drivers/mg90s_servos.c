#include "mg90s_servos.h"
#include "esp_check.h"
#include <stdlib.h>
#include <inttypes.h>`

#define TAG "mg90s_servo"

typedef struct mg90s_servo_t {
    mg90s_servo_config_t cfg;
    uint32_t             max_duty; // (2^res)-1
} mg90s_servo_t;

/* Internal helpers */
static inline uint32_t us_to_duty(const mg90s_servo_t *s, uint16_t us)
{
    const uint32_t period_us = 1000000UL / MG90S_PWM_FREQ_HZ;           // 20 000
    return (us * s->max_duty) / period_us;                              // scale
}

/* API -------------------------------------------------------------------- */

esp_err_t mg90s_create(const mg90s_servo_config_t *cfg, mg90s_handle_t *out)
{
    ESP_RETURN_ON_FALSE(cfg && out, ESP_ERR_INVALID_ARG, TAG, "bad arg");

    /* LEDC timer (shared OK; multiple servos → same freq/res) */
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

    mg90s_servo_t *s = calloc(1, sizeof(*s));
    ESP_RETURN_ON_FALSE(s, ESP_ERR_NO_MEM, TAG, "calloc");
    s->cfg       = *cfg;
    s->max_duty  = (1UL << MG90S_PWM_RES_BITS) - 1;
    *out = s;

    /* Park at 0 ° */
    return mg90s_set_angle(s, 0.0f);
}

esp_err_t mg90s_set_angle(mg90s_handle_t h, float deg)
{
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "handle");
    if (deg < 0) deg = 0;
    if (deg > h->cfg.max_deg) deg = h->cfg.max_deg;

    uint16_t us = h->cfg.min_us +
                  (uint32_t)( (h->cfg.max_us - h->cfg.min_us) * (deg / h->cfg.max_deg) );

    ESP_LOGI(TAG, "min_us=%u  max_us=%u  max_deg=%u  target_deg=%.1f",
         h->cfg.min_us, h->cfg.max_us, h->cfg.max_deg, deg);

    return mg90s_set_pulse_us(h, us);
}

esp_err_t mg90s_set_pulse_us(mg90s_handle_t h, uint16_t us)
{
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "handle");
    uint32_t duty = us_to_duty(h, us);
    ESP_RETURN_ON_ERROR(
        ledc_set_duty(LEDC_LOW_SPEED_MODE, h->cfg.channel, duty),
        TAG, "set duty");
    
    ESP_LOGI(TAG, "Duty: %" PRIu32, duty);

    return ledc_update_duty(LEDC_LOW_SPEED_MODE, h->cfg.channel);

}
