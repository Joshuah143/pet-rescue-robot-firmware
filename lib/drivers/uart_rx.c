#include "uart_rx.h"

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "pid.h"
#include "arm_direct_control.h"

#define TAG "UART_RX"

// Change these to match wiring
#define UART_NUM       UART_NUM_1 // use UART1, leaves console on UART0
#define UART_RX_PIN    36 // GPIO where Pi TX (GPIO14) is wired
#define UART_TX_PIN    39 // optional: Pi RX
#define UART_BAUD      115200

static volatile float g_err_x = 0.0f;
static PID base_pid;
static QueueHandle_t err_q; // (err_x, err_y) queue

typedef struct {
    float err_x;
    float err_y;
} centroid_err_t;

static inline float pixels_to_deg(float px) { return px * 0.20f; }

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
static void uart_rx_print_task(void *arg) {
    centroid_err_t e;
    while (1) {
        if (xQueueReceive(err_q, &e, portMAX_DELAY) == pdTRUE) {
            g_err_x = e.err_x; // keep the freshest horizontal error
        }
    }
}

static void base_pid_task(void *arg) {

    const float setpoint_px = 0.0f;
    TickType_t last = xTaskGetTickCount();
    while (1) {
        float input_px = g_err_x; // current error (px)
        float correction_deg = pid_compute(&base_pid,
                                           setpoint_px,
                                           input_px); // +/- ° to add
        float cur_base_ang;
        arm_direct_get_angles(&cur_base_ang, NULL, NULL, NULL);
        float target = cur_base_ang
                     + pixels_to_deg(correction_deg); // map px→deg
        if (target < 0.0f) target = 0.0f;
        if (target > 180.0f) target = 180.0f;

        arm_direct_set_base(target); // drive servo

        vTaskDelayUntil(&last, pdMS_TO_TICKS(20)); // loop at 50 Hz
    }
}

// Initialize uart
void uart_rx_init(void) {
    // Configure UART
    const uart_config_t uart_cfg = {
        .baud_rate  = UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };
    uart_driver_install(UART_NUM, 2048, 0, 0, NULL, 0);
    uart_param_config (UART_NUM, &uart_cfg);
    uart_set_pin      (UART_NUM, UART_TX_PIN, UART_RX_PIN,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    // Initialize PID
    const PID_Config pid_cfg = {
        .Kp = 0.80f, // start here, tune later
        .Ki = 0.02f,
        .Kd = 0.10f,
        .out_min = -100, // allow +/-100 px in correction
        .out_max =  100,
    };
    pid_init(&base_pid, &pid_cfg);
    // Create a queue for the centroid errors
    err_q = xQueueCreate(1, sizeof(centroid_err_t)); // size 1 -> latest wins

    // Start tasks
    xTaskCreatePinnedToCore(base_pid_task, "base_pid",
                            2048, NULL, 9, NULL, 1);
    xTaskCreatePinnedToCore(uart_rx_reader_task, "uart_reader", 2048, NULL, 10, NULL, 0);
    xTaskCreatePinnedToCore(uart_rx_print_task, "print_task", 2048, NULL,  5, NULL, 1);

    ESP_LOGI(TAG, "UART centering-error receiver started");
}
