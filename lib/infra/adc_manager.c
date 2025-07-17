#include "adc_manager.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <string.h>

static const char *TAG = "adc_manager";

typedef struct {
    adc_oneshot_unit_handle_t handle;
    uint32_t ref_count;
    bool initialized;
} adc_unit_info_t;

static struct {
    adc_unit_info_t units[SOC_ADC_PERIPH_NUM];
    SemaphoreHandle_t mutex;
    bool initialized;
} adc_manager = {0};

esp_err_t adc_manager_init(void) {
    if (adc_manager.initialized) {
        return ESP_OK;
    }
    
    adc_manager.mutex = xSemaphoreCreateMutex();
    if (adc_manager.mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return ESP_ERR_NO_MEM;
    }
    
    memset(&adc_manager.units, 0, sizeof(adc_manager.units));
    adc_manager.initialized = true;
    
    ESP_LOGI(TAG, "ADC manager initialized");
    return ESP_OK;
}

esp_err_t adc_manager_deinit(void) {
    if (!adc_manager.initialized) {
        return ESP_OK;
    }
    
    if (xSemaphoreTake(adc_manager.mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    
    // Delete all ADC handles
    for (int i = 0; i < SOC_ADC_PERIPH_NUM; i++) {
        if (adc_manager.units[i].initialized && adc_manager.units[i].handle) {
            adc_oneshot_del_unit(adc_manager.units[i].handle);
            adc_manager.units[i].handle = NULL;
            adc_manager.units[i].initialized = false;
            adc_manager.units[i].ref_count = 0;
        }
    }
    
    xSemaphoreGive(adc_manager.mutex);
    vSemaphoreDelete(adc_manager.mutex);
    adc_manager.mutex = NULL;
    adc_manager.initialized = false;
    
    ESP_LOGI(TAG, "ADC manager deinitialized");
    return ESP_OK;
}

esp_err_t adc_manager_get_handle(adc_unit_t unit, adc_oneshot_unit_handle_t *handle) {
    if (!adc_manager.initialized) {
        ESP_LOGE(TAG, "ADC manager not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    if (handle == NULL || unit >= SOC_ADC_PERIPH_NUM) {
        return ESP_ERR_INVALID_ARG;
    }
    
    if (xSemaphoreTake(adc_manager.mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    
    esp_err_t ret = ESP_OK;
    adc_unit_info_t *unit_info = &adc_manager.units[unit];
    
    if (!unit_info->initialized) {
        // Create new ADC handle
        adc_oneshot_unit_init_cfg_t init_config = {
            .unit_id = unit,
            .ulp_mode = ADC_ULP_MODE_DISABLE,
        };
        
        ret = adc_oneshot_new_unit(&init_config, &unit_info->handle);
        if (ret == ESP_OK) {
            unit_info->initialized = true;
            unit_info->ref_count = 0;
            ESP_LOGI(TAG, "Created ADC handle for unit %d", unit);
        } else {
            ESP_LOGE(TAG, "Failed to create ADC handle for unit %d: %s", unit, esp_err_to_name(ret));
        }
    }
    
    if (ret == ESP_OK) {
        *handle = unit_info->handle;
        unit_info->ref_count++;
        ESP_LOGD(TAG, "ADC unit %d handle acquired (ref_count: %lu)", unit, unit_info->ref_count);
    }
    
    xSemaphoreGive(adc_manager.mutex);
    return ret;
}

esp_err_t adc_manager_release_handle(adc_unit_t unit) {
    if (!adc_manager.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    
    if (unit >= SOC_ADC_PERIPH_NUM) {
        return ESP_ERR_INVALID_ARG;
    }
    
    if (xSemaphoreTake(adc_manager.mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    
    adc_unit_info_t *unit_info = &adc_manager.units[unit];
    
    if (!unit_info->initialized || unit_info->ref_count == 0) {
        xSemaphoreGive(adc_manager.mutex);
        ESP_LOGW(TAG, "Attempt to release uninitialized or already released ADC unit %d", unit);
        return ESP_ERR_INVALID_STATE;
    }
    
    unit_info->ref_count--;
    ESP_LOGD(TAG, "ADC unit %d handle released (ref_count: %lu)", unit, unit_info->ref_count);
    
    // Note: We don't delete the handle when ref_count reaches 0
    // to allow for potential reuse. The handle will be deleted in deinit.
    
    xSemaphoreGive(adc_manager.mutex);
    return ESP_OK;
}