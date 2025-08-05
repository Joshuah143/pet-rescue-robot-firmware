#include "irs.h"
#include "adc_manager.h"
#include "esp_log.h"
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>

#define FAIL_ON_ERROR 0

static uint8_t mv_to_percentage(const ir_sensor_t *cfg, uint32_t mv) {

    if (mv <= cfg->v_white_mv)
        return 0;
    if (mv >= cfg->v_black_mv)
        return 100;
    return (uint8_t)((mv - cfg->v_white_mv) * 100 / (cfg->v_black_mv - cfg->v_white_mv));
}

void ir_sensor_init(ir_sensor_t *cfg) {
    /* -------- ADC setup -------- */
    ESP_ERROR_CHECK(adc_manager_get_handle(cfg->adc_unit, &cfg->adc_handle));

    adc_oneshot_chan_cfg_t chan_config = {
        .atten = cfg->atten,
        .bitwidth = cfg->bitwidth,
    };

    ESP_ERROR_CHECK(adc_oneshot_config_channel(cfg->adc_handle, cfg->analog_ch, &chan_config));

    /* -------- ADC Calibration -------- */
    adc_cali_line_fitting_config_t cali_config = {
        .unit_id = cfg->adc_unit,
        .atten = cfg->atten,
        .bitwidth = cfg->bitwidth,
    };

    ESP_ERROR_CHECK(adc_cali_create_scheme_line_fitting(&cali_config, &cfg->cali_handle));

    ESP_LOGI(cfg->name, "IR sensor initialized");
}

void ir_sensor_read(ir_sensor_t *cfg) {
    int raw = 0;
    int voltage = 0;

#if FAIL_ON_ERROR
    /* ---- raw ADC reading ---- */
    ESP_ERROR_CHECK(adc_oneshot_read(cfg->adc_handle, cfg->analog_ch, &raw));

    /* ---- raw ADC to mV ---- */
    ESP_ERROR_CHECK(adc_cali_raw_to_voltage(cfg->cali_handle, raw, &voltage));
#else
    /* ---- raw ADC reading ---- */
    esp_err_t ret = adc_oneshot_read(cfg->adc_handle, cfg->analog_ch, &raw);
    if (ret != ESP_OK) {
        ESP_LOGE(cfg->name, "Failed to read ADC channel %d: %s", cfg->analog_ch, esp_err_to_name(ret));
        return;
    }

    /* ---- raw ADC to mV ---- */
    ret = adc_cali_raw_to_voltage(cfg->cali_handle, raw, &voltage);
    if (ret != ESP_OK) {
        ESP_LOGE(cfg->name, "Failed to convert raw ADC to voltage: %s", esp_err_to_name(ret));
        return;
    }
#endif

    cfg->curr_v_mv = (uint16_t)voltage;
    cfg->curr_percentage = mv_to_percentage(cfg, cfg->curr_v_mv);
}

uint16_t ir_sensor_get_mv(ir_sensor_t *cfg) {
    return cfg->curr_v_mv;
}

uint8_t ir_sensor_get_percentage(ir_sensor_t *cfg) {
    return cfg->curr_percentage;
}

void ir_sensor_deinit(ir_sensor_t *cfg) {
    if (cfg->cali_handle) {
        adc_cali_delete_scheme_line_fitting(cfg->cali_handle);
        cfg->cali_handle = NULL;
    }

    if (cfg->adc_handle) {
        adc_manager_release_handle(cfg->adc_unit);
        cfg->adc_handle = NULL;
    }

    ESP_LOGI(cfg->name, "IR sensor deinitialized");
}
