#include "irs.h"
#include <stdlib.h>
#include <stdio.h>
#include "esp_adc_cal.h"
#include "esp_log.h"
#include <inttypes.h> 

static uint8_t mv_to_percentage(const ir_sensor_t *cfg, uint32_t mv) {

    if (mv <= cfg->v_white_mv) return 0;
    if (mv >= cfg->v_black_mv) return 100;
    return (uint8_t)((mv - cfg->v_white_mv) * 100 / (cfg->v_black_mv - cfg->v_white_mv));
}

static esp_adc_cal_characteristics_t adc_chars;

void ir_sensor_init(ir_sensor_t *cfg)
{
    /* -------- ADC setup -------- */
    adc1_config_width(cfg->width);                    
    if (cfg->adc_unit == ADC_UNIT_1) {
        adc1_config_channel_atten(cfg->analog_ch, cfg->atten);
    } else {
        adc2_config_channel_atten(cfg->analog_ch, cfg->atten);
    }

    esp_adc_cal_characterize(cfg->adc_unit, cfg->atten, cfg->width, 1100, &adc_chars); /* 1.1 V eFuse Vref */

    ESP_LOGI(cfg->name, "IR sensor initialized");
}

void ir_sensor_read(ir_sensor_t *cfg)
{
    int raw = 0;
    /* ---- raw ADC to mV ---- */
    if (cfg->adc_unit == ADC_UNIT_1) {
        raw = adc1_get_raw(cfg->analog_ch);
    } else {
        adc2_get_raw(cfg->analog_ch, cfg->width, &raw);
    }
    cfg->curr_v_mv = esp_adc_cal_raw_to_voltage(raw, &adc_chars);

    /* ---- mV to percentage ---- */
    cfg->curr_percentage = mv_to_percentage(cfg, cfg->curr_v_mv);

    /* -------- Log -------- */
    ESP_LOGD(cfg->name, "V = %4" PRIu16 " mV  = %3" PRIu8 "%%", cfg->curr_v_mv, cfg->curr_percentage);
}

uint16_t ir_sensor_get_mv(ir_sensor_t *cfg)
{
    return cfg->curr_v_mv;
}

uint8_t ir_sensor_get_percentage(ir_sensor_t *cfg)
{
    return cfg->curr_percentage;
}
