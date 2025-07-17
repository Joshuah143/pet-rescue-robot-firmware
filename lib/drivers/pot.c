#include "pot.h"
#include "esp_log.h"
#include "esp_err.h"
#include "adc_manager.h"
#include "driver/gpio.h"
#include <string.h>

static const char *TAG = "pot";

#define POT_ADC_ATTENUATION     ADC_ATTEN_DB_11  // For 0-3.3V range

esp_err_t pot_init(pot_handle_t *handle, const pot_config_t *config) {
    if (handle == NULL || config == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    handle->config = *config;
    handle->initialized = false;
    handle->last_raw_value = 2048;  // Default to mid-range
    handle->last_angle_degrees = 0.0f;
    handle->last_read_time = 0;
    
    
    handle->mutex = xSemaphoreCreateMutex();
    if (handle->mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return ESP_ERR_NO_MEM;
    }
    
    // Configure GPIO as input with no pull resistors
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << config->gpio_pin),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE
    };
    gpio_config(&io_conf);
    
    // Get ADC handle from manager
    esp_err_t ret = adc_manager_get_handle(config->adc_unit, &handle->adc_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to get ADC handle: %s", esp_err_to_name(ret));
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
        adc_manager_release_handle(config->adc_unit);
        vSemaphoreDelete(handle->mutex);
        return ret;
    }
    
    handle->initialized = true;
    
    ESP_LOGI(TAG, "Potentiometer initialized on GPIO %d (ADC%d CH%d)", 
             config->gpio_pin, config->adc_unit + 1, config->adc_channel);
    ESP_LOGI(TAG, "ADC handle: %p, Max angle: %lu degrees", handle->adc_handle, (unsigned long)config->max_angle_degrees);
    
    return ESP_OK;
}

esp_err_t pot_deinit(pot_handle_t *handle) {
    if (handle == NULL || !handle->initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    
    handle->initialized = false;
    
    // Release ADC handle
    adc_manager_release_handle(handle->config.adc_unit);
    
    vSemaphoreDelete(handle->mutex);
    
    ESP_LOGI(TAG, "Potentiometer deinitialized");
    return ESP_OK;
}


static esp_err_t pot_read_adc(pot_handle_t *handle, uint32_t *raw_value) {
    if (!handle->initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    
    int adc_reading;
    
    // Try to read ADC with retry logic for ADC2 WiFi conflicts
    esp_err_t ret = ESP_FAIL;
    for (int retry = 0; retry < 3; retry++) {
        ret = adc_oneshot_read(handle->adc_handle, handle->config.adc_channel, &adc_reading);
        if (ret == ESP_OK) {
            *raw_value = (uint32_t)adc_reading;
            // Cache successful reading
            handle->last_raw_value = *raw_value;
            handle->last_read_time = xTaskGetTickCount();
            if (adc_reading == 0 && retry == 0) {
                ESP_LOGW(TAG, "ADC read returned 0 on first try, channel: %d", handle->config.adc_channel);
            }
            return ESP_OK;
        } else {
            ESP_LOGW(TAG, "ADC read failed on retry %d: %s", retry, esp_err_to_name(ret));
        }
        // Small delay before retry
        vTaskDelay(pdMS_TO_TICKS(1));
    } 
    
    // If all retries failed and we have a recent cached value, use it
    TickType_t now = xTaskGetTickCount();
    TickType_t age_ms = (now - handle->last_read_time) * portTICK_PERIOD_MS;
    
    if (age_ms < 1000) {  // Use cache if less than 1 second old
        *raw_value = handle->last_raw_value;
        ESP_LOGD(TAG, "Using cached ADC value due to WiFi conflict");
        return ESP_OK;
    }
    
    return ret;
}

esp_err_t pot_get_angle_degrees(pot_handle_t *handle, float *angle_degrees) {
    if (handle == NULL || !handle->initialized || angle_degrees == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    float angle = 0.0f;
    uint32_t raw_value = 0;
    esp_err_t ret = ESP_OK;
    
    if (xSemaphoreTake(handle->mutex, portMAX_DELAY) == pdTRUE) {
        ret = pot_read_adc(handle, &raw_value);
        if (ret == ESP_OK) {
            angle = ((float)raw_value / 4095.0f) * handle->config.max_angle_degrees;
            float normalized_angle = angle - (handle->config.max_angle_degrees / 2.0f);
            ESP_LOGI(TAG, "Raw ADC: %lu, Angle: %.2f degrees", (unsigned long)raw_value, normalized_angle);
            handle->last_angle_degrees = normalized_angle;
            *angle_degrees = normalized_angle;
        } else {
            // Return cached angle if read failed
            *angle_degrees = handle->last_angle_degrees;
            ret = ESP_OK;  // Don't propagate error if we have cached data
        }
        xSemaphoreGive(handle->mutex);
    }
    
    return ret;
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
