#include "cont_servos.h"
#include "esp_check.h"
#include "esp_log.h"
#include <inttypes.h>
#include <stdlib.h>

static const char *TAG = "cont_servo";

typedef struct cont_servo_t {
    cont_servo_config_t cfg;
    uint32_t max_duty; // (2^res)-1
} cont_servo_t;

/* Internal helpers */
static inline uint32_t us_to_duty(const cont_servo_t *s, uint16_t us) {
    const uint32_t period_us = 1000000UL / cont_PWM_FREQ_HZ; // 20 000
    return (us * s->max_duty) / period_us;                   // scale
}

/* API -------------------------------------------------------------------- */

esp_err_t cont_servo_init(const cont_servo_config_t *cfg, cont_servo_handle_t *out) {
    ESP_RETURN_ON_FALSE(cfg && out, ESP_ERR_INVALID_ARG, TAG, "bad arg");

    /* LEDC timer (shared OK; multiple servos → same freq/res) */
    ledc_timer_config_t tcfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = cont_PWM_RES_BITS,
        .timer_num = cfg->timer,
        .freq_hz = cont_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_LOGI(TAG, "Continuous Motor State: On");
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

    cont_servo_t *s = calloc(1, sizeof(*s));
    ESP_RETURN_ON_FALSE(s, ESP_ERR_NO_MEM, TAG, "calloc");
    s->cfg = *cfg;
    s->max_duty = (1UL << cont_PWM_RES_BITS) - 1;
    *out = s;

    return cont_servo_set_stop(s);
}

esp_err_t cont_servo_set(cont_servo_handle_t h, uint16_t us) {
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "handle");

    uint32_t duty = us_to_duty(h, us);
    ESP_LOGD(TAG, "Setting servo pulse: %d μs, duty: %lu (max: %lu)", us, (unsigned long)duty,
        (unsigned long)h->max_duty);

    ESP_RETURN_ON_ERROR(ledc_set_duty(LEDC_LOW_SPEED_MODE, h->cfg.channel, duty), TAG, "set duty");

    return ledc_update_duty(LEDC_LOW_SPEED_MODE, h->cfg.channel);
}

esp_err_t cont_servo_set_CW(cont_servo_handle_t h) {
    return cont_servo_set(h, 2500);
}

esp_err_t cont_servo_set_CCW(cont_servo_handle_t h) {
    return cont_servo_set(h, 500);
}

esp_err_t cont_servo_set_stop(cont_servo_handle_t h) {
    ESP_LOGI(TAG, "Setting continuous servo STOP (1500 μs)");
    return cont_servo_set(h, 1500); // 1500 μs = neutral/stop position for continuous servos
}

esp_err_t cont_servo_set_speed(cont_servo_handle_t h, float speed) {
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "handle");

    // Clamp speed to -1.0 to 1.0
    if (speed > 1.0f)
        speed = 1.0f;
    if (speed < -1.0f)
        speed = -1.0f;

    uint16_t pulse_us = 1500 + (int16_t)(speed * 1000.0f);

    ESP_LOGD(TAG, "Setting servo speed: %.2f -> %d μs", speed, pulse_us);
    return cont_servo_set(h, pulse_us);
}
