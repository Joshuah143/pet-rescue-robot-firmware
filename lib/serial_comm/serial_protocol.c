#include "serial_protocol.h"
#include "cJSON.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>

static const char *TAG = "serial_protocol";

// UART configuration
#define UART_PORT_NUM UART_NUM_0
#define UART_BAUD_RATE 115200
#define BUF_SIZE 2048

// Protocol framing
#define FRAME_START 0x7E
#define FRAME_END 0x7F
#define FRAME_ESCAPE 0x7D

// Task handles
static TaskHandle_t rx_task_handle = NULL;

// Control parameters
static serial_control_params_t control_params = {.magnitude = 0.0f,
    .direction = 0.0f,
    .drive_kp = 0.00010f,
    .drive_ki = 0.0000f,
    .drive_kd = 0.00025f,
    .base_servo_angle = 90.0f, // Center position
    .shoulder_servo_angle = 90.0f, // Center position
    .elbow_servo_angle = 90.0f, // Center position
    .gripper_servo_angle = 90.0f, // Center position
    .x_distance = 0.0f,
    .y_distance = 0.0f,
    .theta_angle = 0.0f,
    .v_black_mv_sensor1 = 2500,
    .v_white_mv_sensor1 = 100,
    .v_black_mv_sensor2 = 2500,
    .v_white_mv_sensor2 = 100,
    .home_vertical_request = false,
    .sweep_request = false,
    .start_base_angle = 0.0f,
    .end_base_angle = 0.0f,
    .init_shoulder_angle = 90.0f,
    .init_elbow_angle = 90.0f,
    .extended_shoulder_angle = 90.0f,
    .extended_elbow_angle = 90.0f,
    .sweep_speed = 2.0f,
    .detection_voltage_mv = 2000.0f,
    .game_start_request = false,
    .shooter_on = false,
    .return_speed = 0.3f,
    .off_line_magnitude = 0.1f};

static SemaphoreHandle_t params_mutex = NULL;

// Send data with framing
static esp_err_t send_frame(const uint8_t *data, size_t len) {
    // Since we're using USB serial (UART0), we need to be careful about log interference
    // Build complete message first
    char *json_message = malloc(len + 100); // Extra space for prefix and suffix
    if (!json_message) {
        return ESP_ERR_NO_MEM;
    }

    // Format: \n*** JSON START ***\n<json_data>\n*** JSON END ***\n
    // This makes it easy to parse even if logs interrupt
    int msg_len = snprintf(json_message, len + 100,
        "\n*** JSON START ***\n%.*s\n*** JSON END ***\n", (int)len, (const char *)data);

    // Send in one operation to minimize chance of interruption
    uart_write_bytes(UART_PORT_NUM, json_message, msg_len);

    free(json_message);
    return ESP_OK;
}

// Process received JSON message
static void process_json_message(const char *json_str) {
    cJSON *root = cJSON_Parse(json_str);
    if (root == NULL) {
        ESP_LOGE(TAG, "Failed to parse JSON");
        return;
    }

    cJSON *type = cJSON_GetObjectItem(root, "type");
    if (type == NULL || !cJSON_IsString(type)) {
        ESP_LOGE(TAG, "Missing or invalid message type");
        cJSON_Delete(root);
        return;
    }

    if (strcmp(type->valuestring, "control") == 0) {
        // Update control parameters
        if (xSemaphoreTake(params_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            cJSON *item;

            if ((item = cJSON_GetObjectItem(root, "magnitude")) != NULL && cJSON_IsNumber(item)) {
                control_params.magnitude = (float)item->valuedouble;
            }
            if ((item = cJSON_GetObjectItem(root, "direction")) != NULL && cJSON_IsNumber(item)) {
                control_params.direction = (float)item->valuedouble;
            }
            if ((item = cJSON_GetObjectItem(root, "base_servo_angle")) != NULL &&
                cJSON_IsNumber(item)) {
                control_params.base_servo_angle = (float)item->valuedouble;
            }
            if ((item = cJSON_GetObjectItem(root, "shoulder_servo_angle")) != NULL &&
                cJSON_IsNumber(item)) {
                control_params.shoulder_servo_angle = (float)item->valuedouble;
            }
            if ((item = cJSON_GetObjectItem(root, "elbow_servo_angle")) != NULL &&
                cJSON_IsNumber(item)) {
                control_params.elbow_servo_angle = (float)item->valuedouble;
            }
            if ((item = cJSON_GetObjectItem(root, "gripper_servo_angle")) != NULL &&
                cJSON_IsNumber(item)) {
                control_params.gripper_servo_angle = (float)item->valuedouble;
            }

            if ((item = cJSON_GetObjectItem(root, "x_distance")) != NULL &&
                cJSON_IsNumber(item)) {
                control_params.x_distance = (float)item->valuedouble;
            }

            if ((item = cJSON_GetObjectItem(root, "y_distance")) != NULL &&
                cJSON_IsNumber(item)) {
                control_params.y_distance = (float)item->valuedouble;
            }

            if ((item = cJSON_GetObjectItem(root, "theta_angle")) != NULL &&
                cJSON_IsNumber(item)) {
                control_params.theta_angle = (float)item->valuedouble;
            }

            // Update sensor calibration values
            if ((item = cJSON_GetObjectItem(root, "v_black_mv_sensor1")) != NULL &&
                cJSON_IsNumber(item)) {
                control_params.v_black_mv_sensor1 = (uint16_t)item->valueint;
            }
            if ((item = cJSON_GetObjectItem(root, "v_white_mv_sensor1")) != NULL &&
                cJSON_IsNumber(item)) {
                control_params.v_white_mv_sensor1 = (uint16_t)item->valueint;
            }
            if ((item = cJSON_GetObjectItem(root, "v_black_mv_sensor2")) != NULL &&
                cJSON_IsNumber(item)) {
                control_params.v_black_mv_sensor2 = (uint16_t)item->valueint;
            }
            if ((item = cJSON_GetObjectItem(root, "v_white_mv_sensor2")) != NULL &&
                cJSON_IsNumber(item)) {
                control_params.v_white_mv_sensor2 = (uint16_t)item->valueint;
            }
            
            // Shooter control
            if ((item = cJSON_GetObjectItem(root, "shooter_on")) != NULL) {
                if (cJSON_IsBool(item)) {
                    control_params.shooter_on = cJSON_IsTrue(item);
                } else if (cJSON_IsNumber(item)) {
                    control_params.shooter_on = (item->valueint != 0);
                }
            }
            
            // Line following parameters
            if ((item = cJSON_GetObjectItem(root, "return_speed")) != NULL && cJSON_IsNumber(item)) {
                control_params.return_speed = (float)item->valuedouble;
            }
            if ((item = cJSON_GetObjectItem(root, "off_line_magnitude")) != NULL && cJSON_IsNumber(item)) {
                control_params.off_line_magnitude = (float)item->valuedouble;
            }

            xSemaphoreGive(params_mutex);

            // Send acknowledgment
            serial_protocol_send_ack(MSG_TYPE_CONTROL);
        }
    } else if (strcmp(type->valuestring, "pid_params") == 0) {
        // Update PID parameters
        cJSON *kp = cJSON_GetObjectItem(root, "kp");
        cJSON *ki = cJSON_GetObjectItem(root, "ki");
        cJSON *kd = cJSON_GetObjectItem(root, "kd");

        if (kp && ki && kd && cJSON_IsNumber(kp) && cJSON_IsNumber(ki) && cJSON_IsNumber(kd)) {
            // Update stored values
            if (xSemaphoreTake(params_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                control_params.drive_kp = (float)kp->valuedouble;
                control_params.drive_ki = (float)ki->valuedouble;
                control_params.drive_kd = (float)kd->valuedouble;
                xSemaphoreGive(params_mutex);
            }

            serial_protocol_send_ack(MSG_TYPE_PID_PARAMS);

        }
    } else if (strcmp(type->valuestring, "home_vertical") == 0) {
        // Handle home vertical command
        if (xSemaphoreTake(params_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            control_params.home_vertical_request = true;
            xSemaphoreGive(params_mutex);
            ESP_LOGI(TAG, "Home vertical command received");
            serial_protocol_send_ack(MSG_TYPE_CONTROL);
        }
    } else if (strcmp(type->valuestring, "sweep_for_pet") == 0) {
        // Handle sweep for pet command
        if (xSemaphoreTake(params_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            control_params.sweep_request = true;
            
            // Extract sweep parameters
            cJSON *start_angle = cJSON_GetObjectItemCaseSensitive(root, "start_base_angle");
            cJSON *end_angle = cJSON_GetObjectItemCaseSensitive(root, "end_base_angle");
            cJSON *init_shoulder_angle = cJSON_GetObjectItemCaseSensitive(root, "init_shoulder_angle");
            cJSON *init_elbow_angle = cJSON_GetObjectItemCaseSensitive(root, "init_elbow_angle");
            cJSON *extended_shoulder_angle = cJSON_GetObjectItemCaseSensitive(root, "extended_shoulder_angle");
            cJSON *extended_elbow_angle = cJSON_GetObjectItemCaseSensitive(root, "extended_elbow_angle");
            cJSON *sweep_speed = cJSON_GetObjectItemCaseSensitive(root, "sweep_speed");
            cJSON *detection_voltage = cJSON_GetObjectItemCaseSensitive(root, "detection_voltage_mv");
            
            if (cJSON_IsNumber(start_angle)) {
                control_params.start_base_angle = start_angle->valuedouble;
            }
            if (cJSON_IsNumber(end_angle)) {
                control_params.end_base_angle = end_angle->valuedouble;
            }
            if (cJSON_IsNumber(init_shoulder_angle)) {
                control_params.init_shoulder_angle = init_shoulder_angle->valuedouble;
            }
            if (cJSON_IsNumber(init_elbow_angle)) {
                control_params.init_elbow_angle = init_elbow_angle->valuedouble;
            }
            if (cJSON_IsNumber(extended_shoulder_angle)) {
                control_params.extended_shoulder_angle = extended_shoulder_angle->valuedouble;
            }
            if (cJSON_IsNumber(extended_elbow_angle)) {
                control_params.extended_elbow_angle = extended_elbow_angle->valuedouble;
            }
            if (cJSON_IsNumber(sweep_speed)) {
                control_params.sweep_speed = sweep_speed->valuedouble;
            }
            if (cJSON_IsNumber(detection_voltage)) {
                control_params.detection_voltage_mv = detection_voltage->valuedouble;
            }
            
            xSemaphoreGive(params_mutex);
            ESP_LOGI(TAG, "Sweep for pet command received: start=%.1f, end=%.1f, init_shoulder=%.1f, init_elbow=%.1f, ext_shoulder=%.1f, ext_elbow=%.1f, speed=%.1f",
                     (double)control_params.start_base_angle, (double)control_params.end_base_angle,
                     (double)control_params.init_shoulder_angle, (double)control_params.init_elbow_angle,
                     (double)control_params.extended_shoulder_angle, (double)control_params.extended_elbow_angle,
                     (double)control_params.sweep_speed);
            serial_protocol_send_ack(MSG_TYPE_CONTROL);
        }
    } else if (strcmp(type->valuestring, "game_start") == 0) {
        // Handle game start command
        ESP_LOGI(TAG, "Game start command received");
        
        // Set the game start flag so main code can handle it
        if (xSemaphoreTake(params_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            control_params.game_start_request = true;
            xSemaphoreGive(params_mutex);
            serial_protocol_send_ack(MSG_TYPE_CONTROL);
        }
    }

    cJSON_Delete(root);
}

// Receive task
static void serial_rx_task(void *pvParameters) {
    char *line_buffer = malloc(BUF_SIZE);
    size_t line_pos = 0;

    while (1) {
        uint8_t byte;
        int len = uart_read_bytes(UART_PORT_NUM, &byte, 1, pdMS_TO_TICKS(10));

        if (len > 0) {
            if (byte == '\n') {
                // Complete line received
                line_buffer[line_pos] = '\0';

                // Check if it's a JSON message (starts with '{' and ends with '}')
                if (line_pos > 0 && line_buffer[0] == '{' && line_buffer[line_pos - 1] == '}') {
                    process_json_message(line_buffer);
                }

                line_pos = 0;
            } else if (line_pos < BUF_SIZE - 1) {
                line_buffer[line_pos++] = byte;
            }
        }
    }

    free(line_buffer);
}

esp_err_t serial_protocol_init() {

    // Create mutex
    params_mutex = xSemaphoreCreateMutex();
    if (params_mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return ESP_ERR_NO_MEM;
    }

    // Configure UART
    uart_config_t uart_config = {
        .baud_rate = UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(UART_PORT_NUM, BUF_SIZE * 2, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT_NUM, &uart_config));

    // Create receive task
    xTaskCreate(serial_rx_task, "serial_rx", 4096, NULL, 10, &rx_task_handle);

    ESP_LOGI(TAG, "Serial protocol initialized at %d baud", UART_BAUD_RATE);
    return ESP_OK;
}

esp_err_t serial_protocol_send_telemetry(const char *json_str) {
    if (json_str == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    // Parse the incoming telemetry JSON and add msg_type to it
    cJSON *root = cJSON_Parse(json_str);
    if (root == NULL) {
        ESP_LOGE(TAG, "Failed to parse telemetry JSON");
        return ESP_ERR_INVALID_ARG;
    }

    // Add msg_type to the existing telemetry structure
    cJSON_AddNumberToObject(root, "msg_type", MSG_TYPE_TELEMETRY);

    char *msg = cJSON_PrintUnformatted(root);
    if (msg) {
        send_frame((uint8_t *)msg, strlen(msg));
        free(msg);
    }

    cJSON_Delete(root);
    return ESP_OK;
}

serial_control_params_t *serial_protocol_get_control_params(void) {
    return &control_params;
}

esp_err_t serial_protocol_send_ack(uint8_t msg_type) {
    cJSON *root = cJSON_CreateObject();
    cJSON_AddNumberToObject(root, "msg_type", MSG_TYPE_ACK);
    cJSON_AddNumberToObject(root, "ack_type", msg_type);

    char *msg = cJSON_PrintUnformatted(root);
    if (msg) {
        send_frame((uint8_t *)msg, strlen(msg));
        free(msg);
    }

    cJSON_Delete(root);
    return ESP_OK;
}

esp_err_t serial_protocol_send_error(const char *error_msg) {
    cJSON *root = cJSON_CreateObject();
    cJSON_AddNumberToObject(root, "msg_type", MSG_TYPE_ERROR);
    cJSON_AddStringToObject(root, "error", error_msg);

    char *msg = cJSON_PrintUnformatted(root);
    if (msg) {
        send_frame((uint8_t *)msg, strlen(msg));
        free(msg);
    }

    cJSON_Delete(root);
    return ESP_OK;
}