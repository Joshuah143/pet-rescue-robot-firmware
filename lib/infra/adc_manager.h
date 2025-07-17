#ifndef ADC_MANAGER_H
#define ADC_MANAGER_H

#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"

/**
 * Initialize the ADC manager
 * This must be called before any ADC operations
 */
esp_err_t adc_manager_init(void);

/**
 * Deinitialize the ADC manager and free all resources
 */
esp_err_t adc_manager_deinit(void);

/**
 * Get the ADC handle for a specific unit
 * @param unit ADC unit (ADC_UNIT_1 or ADC_UNIT_2)
 * @param handle Pointer to store the handle
 * @return ESP_OK on success
 */
esp_err_t adc_manager_get_handle(adc_unit_t unit, adc_oneshot_unit_handle_t *handle);

/**
 * Release the ADC handle for a specific unit
 * This doesn't delete the handle, just decrements the reference count
 * @param unit ADC unit (ADC_UNIT_1 or ADC_UNIT_2)
 * @return ESP_OK on success
 */
esp_err_t adc_manager_release_handle(adc_unit_t unit);

#endif /* ADC_MANAGER_H */