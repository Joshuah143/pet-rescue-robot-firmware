#include "basket_detection.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_continuous.h"
#include "esp_dsp.h"
#include "esp_timer.h"
#include "irs.h"
#include "stdnoreturn.h"
#include "adc_manager.h"

// Tunable constants
#define SAMPLE_RATE_HZ 20000  // 20kHz sampling rate
#define FFT_SIZE 256  // FFT size
#define TARGET_BIN_1KHZ 13   // 1000Hz * 256 / 20000 = 12.8
#define TARGET_BIN_10KHZ 127 // 10000Hz * 256 / 20000 = 128, but use 127 to avoid Nyquist
#define SAMPLE_PERIOD_US (1000000 / SAMPLE_RATE_HZ) // 50us per sample
#define ADC_CONV_MODE ADC_CONV_SINGLE_UNIT_1
#define ADC_OUTPUT_TYPE ADC_DIGI_OUTPUT_FORMAT_TYPE1
#define ADC_GET_DATA(p_data) ((p_data)->type1.data)

static const char *TAG = "IR_BASKET";

// Buffers & DSP scratch space
static int16_t adc_buf[FFT_SIZE]; // processed samples
static float   fft_buf[FFT_SIZE * 2]; // interleaved real/imag
static float   fft_win[FFT_SIZE]; // Hann window

// Synchronization
static SemaphoreHandle_t mag_mutex = NULL;
static float current_mag_1khz = 0.0f;
static float current_mag_10khz = 0.0f;
static ir_sensor_t *basket_sensor = NULL;

// ADC continuous mode handle
static adc_continuous_handle_t adc_handle = NULL;

// Task handle
static TaskHandle_t basket_task_handle = NULL;

// Detection state
static bool detection_active = false;
static SemaphoreHandle_t detection_control_mutex = NULL;

// Internal helpers
static void compute_magnitudes(const int16_t *samples, float *mag_1khz, float *mag_10khz);
static float compute_magnitude_avg(float *fft_buf, int center_bin, int num_bins);

// Public API functions
uint16_t basket_detection_get_1khz_magnitude(void) {
    float mag = 0.0f;
    if (mag_mutex && xSemaphoreTake(mag_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        mag = current_mag_1khz;
        xSemaphoreGive(mag_mutex);
    }
    return (uint16_t)mag;
}

uint16_t basket_detection_get_10khz_magnitude(void) {
    float mag = 0.0f;
    if (mag_mutex && xSemaphoreTake(mag_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        mag = current_mag_10khz;
        xSemaphoreGive(mag_mutex);
    }
    return (uint16_t)mag;
}

// Initialize basket detection (stores sensor reference)
esp_err_t basket_detection_init(ir_sensor_t *sensor) {
    if (!sensor) {
        ESP_LOGE(TAG, "Sensor parameter is NULL");
        return ESP_ERR_INVALID_ARG;
    }
    
    if (sensor->adc_unit != ADC_UNIT_1) {
        ESP_LOGE(TAG, "Basket detection requires ADC_UNIT_1, got unit %d", sensor->adc_unit);
        return ESP_ERR_INVALID_ARG;
    }
    
    // Store sensor reference
    basket_sensor = sensor;
    
    // Create mutexes
    if (!mag_mutex) {
        mag_mutex = xSemaphoreCreateMutex();
        if (!mag_mutex) {
            ESP_LOGE(TAG, "Failed to create magnitude mutex");
            return ESP_FAIL;
        }
    }
    
    if (!detection_control_mutex) {
        detection_control_mutex = xSemaphoreCreateMutex();
        if (!detection_control_mutex) {
            ESP_LOGE(TAG, "Failed to create control mutex");
            vSemaphoreDelete(mag_mutex);
            mag_mutex = NULL;
            return ESP_FAIL;
        }
    }
    
    // Initialize FFT
    ESP_ERROR_CHECK(dsps_fft2r_init_fc32(NULL, CONFIG_DSP_MAX_FFT_SIZE));
    dsps_wind_hann_f32(fft_win, FFT_SIZE);
    
    ESP_LOGI(TAG, "Basket detection initialized");
    return ESP_OK;
}

// Start basket detection (switches to continuous mode)
esp_err_t basket_detection_start(void) {
    if (!basket_sensor) {
        ESP_LOGE(TAG, "Basket detection not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    xSemaphoreTake(detection_control_mutex, portMAX_DELAY);
    
    if (detection_active) {
        ESP_LOGW(TAG, "Detection already active");
        xSemaphoreGive(detection_control_mutex);
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "Starting basket detection on channel %d", basket_sensor->analog_ch);
    
    // Deinitialize the oneshot ADC for this sensor
    if (basket_sensor->adc_handle) {
        ir_sensor_deinit(basket_sensor);
        basket_sensor->adc_handle = NULL;
    }
    
    // Configure continuous mode
    adc_continuous_handle_cfg_t adc_config = {
        .max_store_buf_size = 1024,
        .conv_frame_size = 256,
    };
    
    ESP_ERROR_CHECK(adc_continuous_new_handle(&adc_config, &adc_handle));
    
    // Configure channel
    adc_continuous_config_t dig_cfg = {
        .sample_freq_hz = SAMPLE_RATE_HZ,
        .conv_mode = ADC_CONV_MODE,
        .format = ADC_OUTPUT_TYPE,
    };
    
    adc_digi_pattern_config_t adc_pattern = {
        .atten = basket_sensor->atten,
        .channel = basket_sensor->analog_ch,
        .unit = ADC_UNIT_1,
        .bit_width = basket_sensor->bitwidth,
    };
    
    dig_cfg.pattern_num = 1;
    dig_cfg.adc_pattern = &adc_pattern;
    
    ESP_ERROR_CHECK(adc_continuous_config(adc_handle, &dig_cfg));
    ESP_ERROR_CHECK(adc_continuous_start(adc_handle));
    
    detection_active = true;
    xSemaphoreGive(detection_control_mutex);
    
    // Create the task if not already running
    if (basket_task_handle == NULL) {
        BaseType_t ret = xTaskCreatePinnedToCore(
            basket_detection_task,
            "basket_detection",
            4096 * 2,
            NULL,
            5,
            &basket_task_handle,
            APP_CPU_NUM
        );
        
        if (ret != pdPASS) {
            ESP_LOGE(TAG, "Failed to create basket detection task");
            basket_detection_stop();
            return ESP_FAIL;
        }
    }
    
    return ESP_OK;
}

// Stop basket detection (switches back to oneshot mode)
esp_err_t basket_detection_stop(void) {
    xSemaphoreTake(detection_control_mutex, portMAX_DELAY);
    
    if (!detection_active) {
        ESP_LOGW(TAG, "Detection not active");
        xSemaphoreGive(detection_control_mutex);
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "Stopping basket detection");
    
    detection_active = false;
    
    // Stop and delete continuous ADC
    if (adc_handle) {
        adc_continuous_stop(adc_handle);
        adc_continuous_deinit(adc_handle);
        adc_handle = NULL;
    }
    
    // Reinitialize sensor in oneshot mode
    if (basket_sensor) {
        ir_sensor_init(basket_sensor);
    }
    
    xSemaphoreGive(detection_control_mutex);
    
    return ESP_OK;
}

// FreeRTOS task
noreturn void basket_detection_task(void *arg) {
    uint8_t result[256] = {0};
    uint32_t ret_num = 0;
    uint32_t cycle_count = 0;
    float max_1khz = 0.0f;
    float max_10khz = 0.0f;
    
    ESP_LOGI(TAG, "Basket detection task started");
    
    while (1) {
        // Wait until detection is active
        xSemaphoreTake(detection_control_mutex, portMAX_DELAY);
        bool active = detection_active;
        xSemaphoreGive(detection_control_mutex);
        
        if (!active || !adc_handle) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        
        // Read continuous data
        esp_err_t ret = adc_continuous_read(adc_handle, result, sizeof(result), &ret_num, 100);
        
        if (ret == ESP_OK && ret_num >= FFT_SIZE * SOC_ADC_DIGI_RESULT_BYTES) {
            // Convert ADC data to samples
            adc_digi_output_data_t *p = (adc_digi_output_data_t*)result;
            for (int i = 0; i < FFT_SIZE; i++) {
                adc_buf[i] = ADC_GET_DATA(p);
                p = (adc_digi_output_data_t*)((uint8_t*)p + SOC_ADC_DIGI_RESULT_BYTES);
            }
            
            // Compute magnitudes
            float mag_1khz, mag_10khz;
            compute_magnitudes(adc_buf, &mag_1khz, &mag_10khz);
            
            // Update shared variables
            if (xSemaphoreTake(mag_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                current_mag_1khz = mag_1khz;
                current_mag_10khz = mag_10khz;
                xSemaphoreGive(mag_mutex);
            }
            
            // Debug logging
            if (mag_1khz > max_1khz) max_1khz = mag_1khz;
            if (mag_10khz > max_10khz) max_10khz = mag_10khz;
            
            if (++cycle_count % 10 == 0) {
                ESP_LOGI(TAG, "Cycle %lu: 1kHz=%.1f (max=%.1f), 10kHz=%.1f (max=%.1f)", 
                         (unsigned long)cycle_count, mag_1khz, max_1khz, mag_10khz, max_10khz);
            }
        }
        
        vTaskDelay(pdMS_TO_TICKS(100)); // Read every 100ms
    }
}

// Deinitialize basket detection
void basket_detection_deinit(void) {
    // Stop detection if running
    basket_detection_stop();
    
    // Delete task
    if (basket_task_handle) {
        vTaskDelete(basket_task_handle);
        basket_task_handle = NULL;
    }
    
    // Delete mutexes
    if (mag_mutex) {
        vSemaphoreDelete(mag_mutex);
        mag_mutex = NULL;
    }
    
    if (detection_control_mutex) {
        vSemaphoreDelete(detection_control_mutex);
        detection_control_mutex = NULL;
    }
    
    basket_sensor = NULL;
}

static void compute_magnitudes(const int16_t *samples, float *mag_1khz, float *mag_10khz) {
    // Apply window and prepare FFT buffer
    for (int i = 0; i < FFT_SIZE; ++i) {
        fft_buf[2*i]   = (float)samples[i] * fft_win[i];
        fft_buf[2*i+1] = 0.0f;
    }
    
    // Perform FFT
    dsps_fft2r_fc32(fft_buf, FFT_SIZE);
    dsps_bit_rev_fc32(fft_buf, FFT_SIZE);
    
    // Calculate 1kHz magnitude (average 3 bins around target)
    *mag_1khz = compute_magnitude_avg(fft_buf, TARGET_BIN_1KHZ, 3);
    
    // Calculate 10kHz magnitude (average 3 bins around target)
    *mag_10khz = compute_magnitude_avg(fft_buf, TARGET_BIN_10KHZ, 3);
}

static float compute_magnitude_avg(float *fft_buf, int center_bin, int num_bins) {
    float total_magnitude = 0.0f;
    int half_bins = num_bins / 2;
    int count = 0;
    
    // Compute average magnitude in neighboring bins
    for (int i = -half_bins; i <= half_bins; i++) {
        int bin = center_bin + i;
        if (bin >= 0 && bin < FFT_SIZE/2) {
            float real = fft_buf[2*bin];
            float imag = fft_buf[2*bin + 1];
            float mag = sqrtf(real*real + imag*imag);
            total_magnitude += mag;
            count++;
        }
    }
    
    // Return average magnitude without excessive normalization
    // The magnitude represents the signal strength in ADC units
    return count > 0 ? (total_magnitude / count) : 0.0f;
}