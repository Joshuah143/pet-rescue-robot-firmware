#include "encoder.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>

static const char *TAG = "encoder";

static void IRAM_ATTR encoder_isr_handler(void *arg) {
    encoder_handle_t *handle = (encoder_handle_t *)arg;
    if (handle == NULL || !handle->initialized) {
        return; // Not initialized or invalid handle
    }

    BaseType_t xHigherPriorityTaskWoken = pdFALSE; // this task will never unblock another

    if (xSemaphoreTakeFromISR(handle->mutex, &xHigherPriorityTaskWoken) == pdTRUE) {
        // Read the current state of the encoder pins
        int a = gpio_get_level(handle->config.pin_a);
        int b = gpio_get_level(handle->config.pin_b);

        // Determine the new state
        encoder_state_t new_state;
        if (a && !b) {
            new_state = a_high_b_low;
        } else if (!a && b) {
            new_state = a_low_b_high;
        } else if (!a && !b) {
            new_state = a_low_b_low;
        } else {
            new_state = a_high_b_high;
        }

        // Quadrature encoder state machine
        // Valid transitions only - reject noise/bouncing
        // Clockwise: 00 -> 10 -> 11 -> 01 -> 00
        // Counter-clockwise: 00 -> 01 -> 11 -> 10 -> 00

        bool valid_transition = false;

        switch (handle->last_state) {
        case a_low_b_low:                    // 00
            if (new_state == a_high_b_low) { // 00 -> 10 (CW)
                handle->position++;
                valid_transition = true;
            } else if (new_state == a_low_b_high) { // 00 -> 01 (CCW)
                handle->position--;
                valid_transition = true;
            }
            break;

        case a_high_b_low:                  // 10
            if (new_state == a_low_b_low) { // 10 -> 00 (CCW)
                handle->position--;
                valid_transition = true;
            } else if (new_state == a_high_b_high) { // 10 -> 11 (CW)
                handle->position++;
                valid_transition = true;
            }
            break;

        case a_high_b_high:                  // 11
            if (new_state == a_high_b_low) { // 11 -> 10 (CCW)
                handle->position--;
                valid_transition = true;
            } else if (new_state == a_low_b_high) { // 11 -> 01 (CW)
                handle->position++;
                valid_transition = true;
            }
            break;

        case a_low_b_high:                    // 01
            if (new_state == a_high_b_high) { // 01 -> 11 (CCW)
                handle->position--;
                valid_transition = true;
            } else if (new_state == a_low_b_low) { // 01 -> 00 (CW)
                handle->position++;
                valid_transition = true;
            }
            break;
        }

        // Only update state if transition was valid
        if (valid_transition) {
            handle->last_state = new_state;
        } else {
            // Invalid transition - likely noise or bounce
            handle->invalid_transitions++;
        }

        // Always increment interrupt counter for debugging
        handle->interrupt_count++;
        xSemaphoreGiveFromISR(handle->mutex, &xHigherPriorityTaskWoken);
    }

    if (xHigherPriorityTaskWoken) {
        portYIELD_FROM_ISR();
    }
}

esp_err_t encoder_init(encoder_handle_t *handle, const encoder_config_t *config) {
    if (handle == NULL || config == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    // Copy config to handle
    handle->config = *config;
    handle->initialized = false;

    // Create mutex for thread-safe operations
    handle->mutex = xSemaphoreCreateMutex();
    if (handle->mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return ESP_ERR_NO_MEM;
    }

    // Initialize GPIO pins as pull-up inputs
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << config->pin_a) | (1ULL << config->pin_b),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE // Trigger on both edges
    };
    esp_err_t ret = gpio_config(&io_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure GPIO pins: %s", esp_err_to_name(ret));
        vSemaphoreDelete(handle->mutex);
        return ret;
    }

    // Install ISR handler for both pins
    ret = gpio_install_isr_service(0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to install ISR service: %s", esp_err_to_name(ret));
        vSemaphoreDelete(handle->mutex);
        return ret;
    }
    ret = gpio_isr_handler_add(config->pin_a, encoder_isr_handler, handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add ISR handler for pin A: %s", esp_err_to_name(ret));
        vSemaphoreDelete(handle->mutex);
        return ret;
    }
    ret = gpio_isr_handler_add(config->pin_b, encoder_isr_handler, handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add ISR handler for pin B: %s", esp_err_to_name(ret));
        gpio_isr_handler_remove(config->pin_a);
        vSemaphoreDelete(handle->mutex);
        return ret;
    }

    handle->initialized = true;
    handle->interrupt_count = 0;
    handle->position = 0;
    handle->invalid_transitions = 0;
    handle->last_state = a_low_b_low; // Initialize to known state
    ESP_LOGI(TAG, "Encoder initialized on pins %d and %d", config->pin_a, config->pin_b);

    return ESP_OK;
}

uint32_t encoder_get_interrupt_count(encoder_handle_t *handle) {
    if (handle == NULL || !handle->initialized) {
        return 0;
    }
    uint32_t count = 0;
    if (xSemaphoreTake(handle->mutex, portMAX_DELAY) == pdTRUE) {
        count = handle->interrupt_count;
        xSemaphoreGive(handle->mutex);
    }
    return count;
}

encoder_state_t encoder_get_state(encoder_handle_t *handle) {
    if (handle == NULL || !handle->initialized) {
        return a_low_b_low;
    }
    encoder_state_t state = a_low_b_low;
    if (xSemaphoreTake(handle->mutex, portMAX_DELAY) == pdTRUE) {
        state = handle->last_state;
        xSemaphoreGive(handle->mutex);
    }
    return state;
}
int32_t encoder_get_position(encoder_handle_t *handle) {
    if (handle == NULL || !handle->initialized) {
        return 0;
    }
    int32_t position = 0;
    if (xSemaphoreTake(handle->mutex, portMAX_DELAY) == pdTRUE) {
        position = handle->position;
        xSemaphoreGive(handle->mutex);
    }
    return position;
}

int32_t encoder_get_position_degrees(encoder_handle_t *handle) {
    if (handle == NULL || !handle->initialized) {
        return 0;
    }
    int32_t position = 0;
    if (xSemaphoreTake(handle->mutex, portMAX_DELAY) == pdTRUE) {
        position = handle->position * 360 / handle->config.counts_per_rotation / 4;
        xSemaphoreGive(handle->mutex);
    }
    return position;
}

esp_err_t encoder_reset_position(encoder_handle_t *handle) {
    if (handle == NULL || !handle->initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(handle->mutex, portMAX_DELAY) == pdTRUE) {
        handle->position = 0;
        xSemaphoreGive(handle->mutex);
        ESP_LOGI(TAG, "Encoder position reset to 0");
        return ESP_OK;
    }
    return ESP_ERR_TIMEOUT;
}
