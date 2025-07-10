#include "pot.h"
#include "esp_log.h"
#include "esp_err.h"
#include <string.h>

static const char *TAG = "pot";

#define POT_ADC_ATTENUATION     ADC_ATTEN_DB_11  // For 0-3.3V range

esp_err_t pot_init(pot_handle_t *handle, const pot_config_t *config) {
    if (handle == NULL || config == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    handle->config = *config;
    handle->initialized = false;
    
    
    handle->mutex = xSemaphoreCreateMutex();
    if (handle->mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return ESP_ERR_NO_MEM;
    }
    
    // TODO: should this be moved since so many drivers need to init the ADC?
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = config->adc_unit,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    
    esp_err_t ret = adc_oneshot_new_unit(&init_config, &handle->adc_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize ADC unit: %s", esp_err_to_name(ret));
        vSemaphoreDelete(handle->mutex);
        return ret;
    }
    
    adc_oneshot_chan_cfg_t chan_config = {
        .atten = POT_ADC_ATTENUATION,
        .bitwidth = ADC_BITWIDTH_12,
    };
    
    ret = adc_oneshot_config_channel(handle->adc_handle, config->adc_channel, &chan_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure ADC channel: %s", esp_err_to_name(ret));
        adc_oneshot_del_unit(handle->adc_handle);
        vSemaphoreDelete(handle->mutex);
        return ret;
    }
    
    handle->initialized = true;
    
    ESP_LOGI(TAG, "Potentiometer initialized on GPIO %d (ADC%d CH%d)", 
             config->gpio_pin, config->adc_unit + 1, config->adc_channel);
    
    return ESP_OK;
}

esp_err_t pot_deinit(pot_handle_t *handle) {
    if (handle == NULL || !handle->initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    
    handle->initialized = false;
    
    adc_oneshot_del_unit(handle->adc_handle);
    vSemaphoreDelete(handle->mutex);
    
    ESP_LOGI(TAG, "Potentiometer deinitialized");
    return ESP_OK;
}


static esp_err_t pot_read_adc(pot_handle_t *handle, uint32_t *raw_value) {
    if (!handle->initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    
    int adc_reading;
    
    esp_err_t ret = adc_oneshot_read(handle->adc_handle, handle->config.adc_channel, &adc_reading);
    if (ret != ESP_OK) {
        return ret;
    }
    
    *raw_value = (uint32_t)adc_reading;
   
    return ESP_OK;
}

float pot_get_angle_degrees(pot_handle_t *handle) {
    if (handle == NULL || !handle->initialized) {
        return 0.0f;
    }
    
    float angle = 0.0f;
    uint32_t raw_value = 0;
    
    if (xSemaphoreTake(handle->mutex, portMAX_DELAY) == pdTRUE) {
        if (pot_read_adc(handle, &raw_value) == ESP_OK) {
            angle = ((float)raw_value / 4095.0f) * handle->config.max_angle_degrees;
        }
        xSemaphoreGive(handle->mutex);
    }

    float normalized_angle = angle - (handle->config.max_angle_degrees / 2.0f);
    
    return normalized_angle;
}

uint32_t pot_get_raw_value(pot_handle_t *handle) {
    if (handle == NULL || !handle->initialized) {
        return 0;
    }
    
    uint32_t raw_value = 0;
    
    if (xSemaphoreTake(handle->mutex, portMAX_DELAY) == pdTRUE) {
        pot_read_adc(handle, &raw_value);
        xSemaphoreGive(handle->mutex);
    }
    
    return raw_value;
}
