#include "uart_rx.h"

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/uart.h"
#include "esp_log.h"

#define TAG "UART_RX"

// Change these to match wiring
#define UART_NUM       UART_NUM_1 // use UART1, leaves console on UART0
#define UART_RX_PIN    36 // GPIO where Pi TX (GPIO14) is wired
#define UART_TX_PIN    39 // optional: Pi RX
#define UART_BAUD      115200

static QueueHandle_t err_q; // (err_x, err_y) queue

typedef struct {
    float err_x;
    float err_y;
} centroid_err_t;

// UART reader task: state machine
static void uart_rx_reader_task(void *arg)
{
    uint8_t byte;
    enum { 
        WAIT_START, 
        READ_PAYLOAD, 
        WAIT_STOP 
    } state = WAIT_START;
    uint8_t buf[8];
    size_t idx = 0;
    centroid_err_t e;

    while (true) {
        int len = uart_read_bytes(UART_NUM, &byte, 1, pdMS_TO_TICKS(20));
        if (len != 1) continue;

        switch (state) {
        case WAIT_START:
            if (byte == 0xAA) { 
                state = READ_PAYLOAD; idx = 0; 
            }
            break;

        case READ_PAYLOAD:
            buf[idx++] = byte;
            if (idx == 8) state = WAIT_STOP;
            break;

        case WAIT_STOP:
            if (byte == 0x55) {
                memcpy(&e, buf, 8); // little‑endian -> struct
                xQueueOverwrite(err_q, &e); // drop oldest if full
            }
            state = WAIT_START;
            break;
        }
    }
}

// Basic consumer task: prints values
static void uart_rx_print_task(void *arg)
{
    centroid_err_t e = {0};
    while (true) {
        if (xQueueReceive(err_q, &e, portMAX_DELAY) == pdTRUE) {
            ESP_LOGI(TAG, "err_x = %+0.3f   err_y = %+0.3f", e.err_x, e.err_y);
            // TODO: pass servo‑drive function instead of logging
        }
    }
}

// Initialize uart
void uart_rx_init(void)
{
    // Configure UART
    const uart_config_t cfg = {
        .baud_rate  = UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };
    uart_driver_install(UART_NUM, 2048, 0, 0, NULL, 0);
    uart_param_config (UART_NUM, &cfg);
    uart_set_pin      (UART_NUM, UART_TX_PIN, UART_RX_PIN,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    // Create a queue for the centroid errors
    err_q = xQueueCreate(1, sizeof(centroid_err_t)); // size 1 -> latest wins

    // Start tasks
    xTaskCreatePinnedToCore(uart_rx_reader_task, "uart_reader", 2048, NULL, 10, NULL, 0);
    xTaskCreatePinnedToCore(uart_rx_print_task, "print_task", 2048, NULL,  5, NULL, 1);

    ESP_LOGI(TAG, "UART centering‑error receiver started");
}
