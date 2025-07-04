#include "irs.h"
#include <stdlib.h>
#include <stdio.h>
#include "esp_adc_cal.h"
#include "esp_log.h"
#include "freertos/task.h"
#include <inttypes.h> 

static uint8_t mv_to_percentage(const ir_sensor_t *cfg, uint32_t mv) {

    if (mv <= cfg->v_white_mv) return 0;
    if (mv >= cfg->v_black_mv) return 100;
    return (uint8_t)((mv - cfg->v_white_mv) * 100 / (cfg->v_black_mv - cfg->v_white_mv));
}

static void ir_task(void *arg)
{
    /* -- Copy config locally and give heap back ----- */
    ir_sensor_t cfg = *(ir_sensor_t *)arg;
    free(arg);

    esp_adc_cal_characteristics_t adc_chars;

    /* -------- ADC setup -------- */
    adc1_config_width(cfg.width);                    
    if (cfg.adc_unit == ADC_UNIT_1) {
        adc1_config_channel_atten(cfg.analog_ch, cfg.atten);
    } else {
        adc2_config_channel_atten(cfg.analog_ch, cfg.atten);
    }

    esp_adc_cal_characterize(cfg.adc_unit, cfg.atten, cfg.width, 1100, &adc_chars); /* 1.1 V eFuse Vref */

    ESP_LOGI(cfg.name, "IR task running");

    while (true) {
        int raw = 0;
        /* ---- raw ADC to mV ---- */
        if (cfg.adc_unit == ADC_UNIT_1) {
            raw = adc1_get_raw(cfg.analog_ch);
        } else {
            adc2_get_raw(cfg.analog_ch, cfg.width, &raw);
        }
        cfg.curr_v_mv = esp_adc_cal_raw_to_voltage(raw, &adc_chars);

        /* ---- mV to percentage ---- */
        cfg.curr_percentage = mv_to_percentage(&cfg, cfg.curr_v_mv);

        /* -------- Log -------- */
        ESP_LOGI(cfg.name, "V = %4" PRIu16 " mV  = %3" PRIu8 "%%", cfg.curr_v_mv, cfg.curr_percentage);

        vTaskDelay(pdMS_TO_TICKS(cfg.sample_ms));
    }
}

void init_ir_task(const ir_sensor_t *user_cfg)
{
    /* Give the task its own heap-allocated copy of the config */
    ir_sensor_t *cfg = malloc(sizeof(ir_sensor_t));
    if (!cfg) { ESP_LOGE("IR", "malloc failed"); return; }
    *cfg = *user_cfg;

    xTaskCreatePinnedToCore(ir_task,
                            cfg->name ? cfg->name : "ir_task",
                            2048, cfg,
                            tskIDLE_PRIORITY + 1,
                            NULL, cfg->core);
}
