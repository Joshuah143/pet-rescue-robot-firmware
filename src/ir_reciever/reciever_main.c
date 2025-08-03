#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_adc/adc_continuous.h"
#include "esp_dsp.h"

#define SAMPLE_RATE     10000
#define FFT_SIZE        1024
#define ADC_CHANNEL     ADC_CHANNEL_0 // GPIO36
#define MODE_PIN        GPIO_NUM_4

static const char *TAG = "ADC_FFT";

float fft_input[FFT_SIZE * 2]; // Interleaved real/imag
float fft_output[FFT_SIZE];

void normalize_buffer(float *buf, int len) {
    // Stub for normalization (e.g., DC offset removal)
    // You can implement mean subtraction or peak normalization here
}

void app_main(void) {
    // === GPIO Setup ===
    gpio_set_direction(MODE_PIN, GPIO_MODE_INPUT);

    // === ADC Config ===
    adc_continuous_handle_t adc_handle;
    adc_continuous_handle_cfg_t handle_cfg = {
        .max_store_buf_size = FFT_SIZE * sizeof(adc_digi_output_data_t),
        .conv_frame_size = FFT_SIZE * sizeof(adc_digi_output_data_t),
    };
    ESP_ERROR_CHECK(adc_continuous_new_handle(&handle_cfg, &adc_handle));

    adc_digi_pattern_config_t pattern = {
        .atten = ADC_ATTEN_DB_11,
        .channel = 0,
        .unit = ADC_UNIT_1,
        .bit_width = ADC_BITWIDTH_12,
    };

    adc_continuous_config_t adc_config = {
        .sample_freq_hz = 10000,
        .conv_mode = ADC_CONV_SINGLE_UNIT_1,
        .format = ADC_DIGI_OUTPUT_FORMAT_TYPE1,
        .pattern_num = 1,
        .adc_pattern = &pattern,
    };

    ESP_ERROR_CHECK(adc_continuous_config(adc_handle, &adc_config));
    ESP_ERROR_CHECK(adc_continuous_start(adc_handle));

    // === DSP Init ===
    ESP_ERROR_CHECK(dsps_fft2r_init_fc32(NULL, 0));

    // while (1) {
    //     uint8_t raw_buf[FFT_SIZE * sizeof(adc_digi_output_data_t)];
    //     uint32_t actual_read = 0;
    //     esp_err_t ret = adc_continuous_read(adc_handle, raw_buf, sizeof(raw_buf), &actual_read, 1000);

    //     if (ret == ESP_OK && actual_read > 0) {
    //         int sample_count = actual_read / sizeof(adc_digi_output_data_t);
    //         adc_digi_output_data_t *samples = (adc_digi_output_data_t *)raw_buf;

    //         for (int i = 0; i < sample_count; i++) {
    //             float val = ((float)samples[i].type1.data - 2048.0f) / 2048.0f;
    //             fft_input[2 * i] = val;
    //             fft_input[2 * i + 1] = 0.0f; // Imaginary part
    //         }

    //         normalize_buffer(fft_input, sample_count);

    //         dsps_fft2r_fc32(fft_input, FFT_SIZE);
    //         dsps_bit_rev_fc32(fft_input, FFT_SIZE);

    //         for (int i = 0; i < FFT_SIZE; i++) {
    //             float re = fft_input[2 * i];
    //             float im = fft_input[2 * i + 1];
    //             fft_output[i] = sqrtf(re * re + im * im);
    //         }

    //         bool mode_high = gpio_get_level(MODE_PIN);
    //         int target_bin = mode_high ? 102 : 10; // Adjusted: 10kHz/1kHz @ 100kHz / 1024
    //         const char *mode_str = mode_high ? "10kHz" : "1kHz";

    //         float magnitude = fft_output[target_bin];
    //         ESP_LOGI(TAG, "Mode: %s, Bin[%d] Magnitude: %.2f", mode_str, target_bin, magnitude);
    //     } else {
    //         ESP_LOGW(TAG, "ADC read error or timeout");
    //     }

    //     vTaskDelay(pdMS_TO_TICKS(50));
    // }
}
