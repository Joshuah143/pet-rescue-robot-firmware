//
// Created by Joshua Himmens on 2025-08-03.
//

#ifdef BEACON

#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/dac.h"
#include "driver/timer.h"
#include "soc/timer_group_struct.h"
#include "esp_log.h"
#include "stdnoreturn.h"

static const char *TAG = "ir_beacon";

#define DAC_CHANNEL DAC_CHANNEL_1  // GPIO25
#define SAMPLE_RATE 20000  // 20kHz sampling rate for smooth 1kHz sine wave
#define FREQUENCY 1000     // 1kHz sine wave
#define AMPLITUDE 45      // Half of 8-bit DAC range (0-255)
#define OFFSET 170         // DC offset to center the sine wave

// Pre-calculated sine wave lookup table
#define LUT_SIZE 20  // 20 samples per period for 1kHz at 20kHz sample rate
static uint8_t sine_wave_lut[LUT_SIZE];
static volatile uint32_t lut_index = 0;

#define TIMER_GROUP 0
#define TIMER_NUM 0

static void IRAM_ATTR timer_isr(void *arg) {
    // Clear interrupt
    TIMERG0.int_clr_timers.val = BIT(0);  // Clear timer 0 interrupt
    
    // Output next sine wave sample
    dac_output_voltage(DAC_CHANNEL, sine_wave_lut[lut_index]);
    
    // Increment index with wrap-around
    lut_index++;
    if (lut_index >= LUT_SIZE) {
        lut_index = 0;
    }
    
    // Re-enable alarm
    TIMERG0.hw_timer[0].config.tx_alarm_en = 1;
}

noreturn void generate_sine_wave_task(void *pvParameter) {
    // Enable DAC channel
    ESP_ERROR_CHECK(dac_output_enable(DAC_CHANNEL));
    
    ESP_LOGI(TAG, "Starting 1kHz sine wave generation on DAC1");
    
    // Pre-calculate sine wave lookup table
    for (int i = 0; i < LUT_SIZE; i++) {
        float angle = 2.0f * M_PI * i / (float)LUT_SIZE;
        float sine_value = sinf(angle);
        sine_wave_lut[i] = (uint8_t)(OFFSET + AMPLITUDE * sine_value);
    }
    
    // Configure hardware timer
    timer_config_t config = {
        .alarm_en = TIMER_ALARM_EN,
        .counter_en = TIMER_PAUSE,
        .intr_type = TIMER_INTR_LEVEL,
        .counter_dir = TIMER_COUNT_UP,
        .auto_reload = TIMER_AUTORELOAD_EN,
        .divider = 80   // 80MHz / 80 = 1MHz timer clock
    };
    
    timer_init(TIMER_GROUP, TIMER_NUM, &config);
    timer_set_counter_value(TIMER_GROUP, TIMER_NUM, 0);
    timer_set_alarm_value(TIMER_GROUP, TIMER_NUM, 50);  // 1MHz / 50 = 20kHz
    timer_enable_intr(TIMER_GROUP, TIMER_NUM);
    timer_isr_register(TIMER_GROUP, TIMER_NUM, timer_isr, NULL, ESP_INTR_FLAG_IRAM, NULL);
    timer_start(TIMER_GROUP, TIMER_NUM);
    
    // Task can now just monitor
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        ESP_LOGI(TAG, "Sine wave running, index: %lu", lut_index);
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "IR Beacon starting - generating 1kHz sine wave");
    
    // Create sine wave generation task with high priority
    xTaskCreate(generate_sine_wave_task, 
                "sine_wave_gen", 
                2048, 
                NULL, 
                configMAX_PRIORITIES - 1,  // High priority for timing accuracy
                NULL);
}

#endif