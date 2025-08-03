//
// Created by Joshua Himmens on 2025-08-03
// Updated to use an “arbitrary‐frequency” Goertzel (no bin rounding),
// so you measure exactly 1 kHz and 10 kHz amplitudes.
//
#ifdef RECEIVER

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "driver/adc.h"
#include "driver/dac.h"
#include "esp_adc/adc_continuous.h"

static const char *TAG = "ir_receiver";

// ADC settings
#define ADC_UNIT        ADC_UNIT_1
#define ADC_CHANNEL     ADC_CHANNEL_1    // GPIO36
#define ADC_ATTEN       ADC_ATTEN_DB_11
#define ADC_BIT_WIDTH   ADC_WIDTH_BIT_12

// Sampling + buffer
#define SAMPLE_RATE     50000u           // 50 kHz sampling
#define BUF_SIZE        1024             // must match Goertzel length
#define CONV_FRAME_SIZE 256              // bytes/read from ADC
#define VREF            3.30f            // full‐scale ADC rail in volts

// ring buffer for continuous sampling
static float  ring_buffer[BUF_SIZE];
static int    write_index   = 0;
static int    sample_count  = 0;
static bool   buffer_ready  = false;
static SemaphoreHandle_t buffer_mutex = NULL;

static adc_continuous_handle_t adc_handle = NULL;
static TaskHandle_t            proc_task_handle = NULL;

// ISR callback: notify processing task
static bool IRAM_ATTR on_adc_done(adc_continuous_handle_t h,
                                  const adc_continuous_evt_data_t *e, void *u)
{
    BaseType_t w = pdFALSE;
    vTaskNotifyGiveFromISR(proc_task_handle, &w);
    return (w == pdTRUE);
}

static void init_adc(void)
{
    adc_continuous_handle_cfg_t cfg = {
        .max_store_buf_size = 1024,
        .conv_frame_size    = CONV_FRAME_SIZE,
    };
    ESP_ERROR_CHECK(adc_continuous_new_handle(&cfg, &adc_handle));

    adc_continuous_config_t dig_cfg = {
        .sample_freq_hz = SAMPLE_RATE,
        .conv_mode      = ADC_CONV_SINGLE_UNIT_1,
        .format         = ADC_DIGI_OUTPUT_FORMAT_TYPE1,
    };
    adc_digi_pattern_config_t pat = {
        .atten     = ADC_ATTEN,
        .channel   = ADC_CHANNEL,
        .unit      = ADC_UNIT,
        .bit_width = ADC_BIT_WIDTH,
    };
    dig_cfg.pattern_num = 1;
    dig_cfg.adc_pattern = &pat;

    ESP_ERROR_CHECK(adc_continuous_config(adc_handle, &dig_cfg));

    adc_continuous_evt_cbs_t cbs = { .on_conv_done = on_adc_done };
    ESP_ERROR_CHECK(adc_continuous_register_event_callbacks(adc_handle, &cbs, NULL));
    ESP_ERROR_CHECK(adc_continuous_start(adc_handle));
}

static void init_dac(void)
{
    ESP_ERROR_CHECK(dac_output_enable(DAC_CHANNEL_1));
    ESP_ERROR_CHECK(dac_output_enable(DAC_CHANNEL_2));
}

// push new samples into ring buffer
static void process_adc_data(uint8_t *data, uint32_t length)
{
    int count = length / sizeof(adc_digi_output_data_t);
    adc_digi_output_data_t *d = (adc_digi_output_data_t*)data;

    xSemaphoreTake(buffer_mutex, portMAX_DELAY);
    for (int i = 0; i < count; i++) {
        float norm = ((float)d[i].type1.data - 2048.0f) / 2048.0f;
        ring_buffer[write_index] = norm;
        write_index = (write_index + 1) % BUF_SIZE;
        if (sample_count < BUF_SIZE) {
            sample_count++;
            if (sample_count == BUF_SIZE) {
                buffer_ready = true;
            }
        }
    }
    xSemaphoreGive(buffer_mutex);
}

// Goertzel for an arbitrary targetHz (no bin rounding)
static float goertzel_peak(const float *x, int N, float fs, float targetHz)
{
    float omega = 2.0f * M_PI * targetHz / fs;
    float coeff = 2.0f * cosf(omega);
    float s0 = 0, s1 = 0, s2 = 0;

    for (int i = 0; i < N; i++) {
        s0 = x[i] + coeff * s1 - s2;
        s2 = s1;
        s1 = s0;
    }

    // compute real & imag at targetHz
    float real =  s1 - s2 * cosf(omega);
    float imag =        s2 * sinf(omega);

    // return peak amplitude, normalized to input scale
    return sqrtf(real*real + imag*imag) * (2.0f / N);
}

static void processing_task(void *pv)
{
    float linear_buf[BUF_SIZE];
    uint8_t *adc_data = malloc(CONV_FRAME_SIZE);
    assert(adc_data);

    ESP_LOGI(TAG,
             "Proc task up: SR=%uHz, Len=%u, Δf=%.2fHz/bin",
             SAMPLE_RATE, BUF_SIZE, (float)SAMPLE_RATE / BUF_SIZE);

    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        uint32_t got = 0;
        if (adc_continuous_read(adc_handle, adc_data, CONV_FRAME_SIZE, &got, 0) == ESP_OK) {
            process_adc_data(adc_data, got);

            if (buffer_ready) {
                // unwrap ring to linear_buf
                int start = write_index;
                xSemaphoreTake(buffer_mutex, portMAX_DELAY);
                for (int i = 0; i < BUF_SIZE; i++) {
                    linear_buf[i] = ring_buffer[(start + i) % BUF_SIZE];
                }
                xSemaphoreGive(buffer_mutex);

                // optional: dump for plotting
                // printf("DATA_START\n");
                // for (int i = 0; i < BUF_SIZE; i++) {
                //     printf("%f\n", linear_buf[i]);
                // }
                // printf("DATA_END\n");

                // measure 1 kHz & 10 kHz amplitudes
                float mag1  = goertzel_peak(linear_buf, BUF_SIZE, SAMPLE_RATE, 1000.0f);
                float mag10 = goertzel_peak(linear_buf, BUF_SIZE, SAMPLE_RATE,10000.0f);

                // convert normalized mag→volts peak (±1⇒±VREF/2)
                float amp1V  = mag1  * (VREF/2.0f);
                float amp10V = mag10 * (VREF/2.0f);

                // output to DAC (0–255)
                uint8_t v1  = (uint8_t)fminf(amp1V  * (255.0f/(VREF/2.0f)), 255.0f);
                uint8_t v10 = (uint8_t)fminf(amp10V * (255.0f/(VREF/2.0f)), 255.0f);
                dac_output_voltage(DAC_CHANNEL_1, v1);
                dac_output_voltage(DAC_CHANNEL_2, v10);

                ESP_LOGI(TAG,
                         "1 kHz: %.3f V | 10 kHz: %.3f V",
                         amp1V, amp10V);

                // reset
                sample_count = 0;
                buffer_ready  = false;
            }
        }
    }

    free(adc_data);
}

void app_main(void)
{
    ESP_LOGI(TAG, "IR Receiver (Goertzel v2) starting");
    buffer_mutex = xSemaphoreCreateMutex();
    assert(buffer_mutex);

    init_dac();
    xTaskCreate(processing_task,
                "proc_task",
                8*1024,
                NULL,
                configMAX_PRIORITIES - 1,
                &proc_task_handle);

    init_adc();
}

#endif  // RECEIVER