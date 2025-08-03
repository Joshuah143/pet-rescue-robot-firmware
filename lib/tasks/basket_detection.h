#ifndef BASKET_DETECTION_H
#define BASKET_DETECTION_H

#include <stdint.h>
#include "esp_err.h"
#include "irs.h"

// Initialize basket detection (stores sensor reference)
esp_err_t basket_detection_init(ir_sensor_t *sensor);

// Start basket detection (switches ADC to continuous mode)
esp_err_t basket_detection_start(void);

// Stop basket detection (switches ADC back to oneshot mode)
esp_err_t basket_detection_stop(void);

// Deinitialize basket detection
void basket_detection_deinit(void);

// FreeRTOS basket detection task (internal use)
void basket_detection_task(void *arg);

// Get the current 1kHz magnitude reading
uint16_t basket_detection_get_1khz_magnitude(void);

// Get the current 10kHz magnitude reading
uint16_t basket_detection_get_10khz_magnitude(void);

#endif /* BASKET_DETECTION_H */