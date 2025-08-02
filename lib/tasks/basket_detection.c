#include "basket_detection.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/adc.h"
#include "esp_dsp.h"
#include "esp_timer.h"
#include "irs.h"

// Tunable constants
#define SAMPLE_RATE_HZ 8000
#define SAMPLE_PERIOD_US (1000000 / SAMPLE_RATE_HZ)
#define FFT_SIZE 256
#define TARGET_BIN 32 // 1000 Hz * 256 / 8000
#define CALIBRATION_FRAMES 40 // 1.3s ambient capture

static const char *TAG = "IR1k_raw";

// Buffers & DSP scratch space
static int16_t adc_buf[FFT_SIZE]; // raw 12‑bit samples
static float   fft_buf[FFT_SIZE * 2]; // interleaved real/imag
static float   fft_win[FFT_SIZE]; // Hann window

// Internal helpers
static void  init_adc_raw(ir_sensor_t *sensor);
static void  init_fft_window(void);
static float get_1khz_magnitude(const int16_t *samples);

// FreeRTOS task
void basket_detection_task(void *arg) {
    ir_sensor_t *sensor = (ir_sensor_t *)arg;
    if (!sensor || sensor->adc_unit != ADC_UNIT_1) {
        ESP_LOGE(TAG, "Sensor config missing or not on ADC_UNIT_1 - aborting");
        vTaskDelete(NULL);
    }

    ESP_LOGI(TAG, "Starting basket_detection_task on channel %d (%s)",
             sensor->analog_ch, sensor->name);

    init_adc_raw(sensor);
    init_fft_window();

    // Ambient noise calibration
    float noise_avg = 0.0f;
    for (int f = 0; f < CALIBRATION_FRAMES; ++f) {
        for (int i = 0; i < FFT_SIZE; ++i) {
            uint32_t t0 = esp_timer_get_time();
            adc_buf[i] = adc1_get_raw(sensor->analog_ch);
            while ((esp_timer_get_time() - t0) < SAMPLE_PERIOD_US) {
                ;
            }
        }
        noise_avg += get_1khz_magnitude(adc_buf);
    }
    noise_avg /= CALIBRATION_FRAMES;
    ESP_LOGI(TAG, "Ambient |1 kHz| = %.3f (sensor: %s)", noise_avg, sensor->name);

    // Continuous measurement loop
    for (;;) {
        // Acquire frame
        for (int i = 0; i < FFT_SIZE; ++i) {
            uint32_t t0 = esp_timer_get_time();
            adc_buf[i] = adc1_get_raw(sensor->analog_ch);
            while ((esp_timer_get_time() - t0) < SAMPLE_PERIOD_US) {
                ;
            }
        }

        // Compute magnitude
        float mag = get_1khz_magnitude(adc_buf);
        // Update ir sensor struct
        sensor->mag_1kHz = (uint16_t)mag;
        // TODO: push `mag` to a queue or global variable for your homing logic
    }
}

// Helper functions
static void init_adc_raw(ir_sensor_t *sensor) {
    adc1_config_width(sensor->bitwidth);
    adc1_config_channel_atten(sensor->analog_ch, sensor->atten);
}

static void init_fft_window(void) {
    ESP_ERROR_CHECK(dsps_fft2r_init_fc32(NULL, CONFIG_DSP_MAX_FFT_SIZE));
    dsps_wind_hann_f32(fft_win, FFT_SIZE);
}

static float get_1khz_magnitude(const int16_t *samples) {
    for (int i = 0; i < FFT_SIZE; ++i) {
        fft_buf[2*i]   = (float)samples[i] * fft_win[i];
        fft_buf[2*i+1] = 0.0f;
    }
    dsps_fft2r_fc32(fft_buf, FFT_SIZE);
    dsps_bit_rev_fc32(fft_buf, FFT_SIZE);
    float real = fft_buf[2*TARGET_BIN];
    float imag = fft_buf[2*TARGET_BIN + 1];
    return sqrtf(real*real + imag*imag);
}