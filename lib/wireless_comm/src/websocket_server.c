#include "websocket_server.h"
#include "web_interface.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "cJSON.h"
#include <string.h>

static const char *TAG = "websocket_server";
static httpd_handle_t server = NULL;
// Callbacks for PID parameter access
static get_pid_params_fn get_pid_callback = NULL;
static set_pid_params_fn set_pid_callback = NULL;
// Control parameters storage
static robot_control_params_t control_params = {
    .kp = 0.0,
    .ki = 0.0,
    .kd = 0.0,
    .magnitude = 0.0,
    .direction = 0.0,
    .v_black_mv_sensor1 = 0,
    .v_white_mv_sensor1 = 0,
    .v_black_mv_sensor2 = 0,
    .v_white_mv_sensor2 = 0
};

static esp_err_t handle_ws_message(httpd_req_t *req, httpd_ws_frame_t *ws_pkt) {
    if (ws_pkt->type == HTTPD_WS_TYPE_TEXT && ws_pkt->payload) {
        // Payload is already null-terminated from calloc
        ESP_LOGI(TAG, "Received message: %s", (char*)ws_pkt->payload);
        
        cJSON *root = cJSON_Parse((char*)ws_pkt->payload);
        if (root == NULL) {
            ESP_LOGE(TAG, "Failed to parse JSON from: %s", (char*)ws_pkt->payload);
            return ESP_FAIL;
        }
        
        cJSON *type = cJSON_GetObjectItem(root, "type");
        if (type && cJSON_IsString(type)) {
            if (strcmp(type->valuestring, "get_params") == 0) {
                // Handle GET request - use callback to get PID values
                float kp_value = control_params.kp;
                float ki_value = control_params.ki;
                float kd_value = control_params.kd;
                if (get_pid_callback) {
                    get_pid_callback(&kp_value, &ki_value, &kd_value);
                }
                
                cJSON *response = cJSON_CreateObject();
                cJSON_AddStringToObject(response, "type", "param_values");
                cJSON_AddNumberToObject(response, "kp", kp_value);
                cJSON_AddNumberToObject(response, "ki", ki_value);
                cJSON_AddNumberToObject(response, "kd", kd_value);
                cJSON_AddNumberToObject(response, "magnitude", control_params.magnitude);
                cJSON_AddNumberToObject(response, "direction", control_params.direction);
                
                char *response_str = cJSON_Print(response);
                httpd_ws_frame_t ws_response = {
                    .type = HTTPD_WS_TYPE_TEXT,
                    .payload = (uint8_t *)response_str,
                    .len = strlen(response_str),
                    .final = true
                };
                httpd_ws_send_frame(req, &ws_response);
                
                cJSON_Delete(response);
                free(response_str);
                
            } else if (strcmp(type->valuestring, "set_params") == 0) {
                // Handle SET request
                cJSON *params = cJSON_GetObjectItem(root, "params");
                
                if (params) {
                    cJSON *kp = cJSON_GetObjectItem(params, "kp");
                    cJSON *ki = cJSON_GetObjectItem(params, "ki");
                    cJSON *kd = cJSON_GetObjectItem(params, "kd");
                    cJSON *magnitude = cJSON_GetObjectItem(params, "magnitude");
                    cJSON *direction = cJSON_GetObjectItem(params, "direction");
                    cJSON *v_black_mv_sensor1 = cJSON_GetObjectItem(params, "v_black_mv_sensor1");
                    cJSON *v_white_mv_sensor1 = cJSON_GetObjectItem(params, "v_white_mv_sensor1");
                    cJSON *v_black_mv_sensor2 = cJSON_GetObjectItem(params, "v_black_mv_sensor2");
                    cJSON *v_white_mv_sensor2 = cJSON_GetObjectItem(params, "v_white_mv_sensor2");
                    
                    // Update PID parameters using callback
                    if (kp && cJSON_IsNumber(kp)) {
                        control_params.kp = kp->valuedouble;
                    }
                    if (ki && cJSON_IsNumber(ki)) {
                        control_params.ki = ki->valuedouble;
                    }
                    if (kd && cJSON_IsNumber(kd)) {
                        control_params.kd = kd->valuedouble;
                    }
                    
                    // Call the callback to update PID controller
                    if (set_pid_callback) {
                        set_pid_callback(control_params.kp, control_params.ki, control_params.kd);
                    }
                    if (magnitude && cJSON_IsNumber(magnitude)) {
                        control_params.magnitude = magnitude->valuedouble;
                    }
                    if (direction && cJSON_IsNumber(direction)) {
                        control_params.direction = direction->valuedouble;
                    }
                    
                    // Store sensor calibration values
                    if (v_black_mv_sensor1 && cJSON_IsNumber(v_black_mv_sensor1)) {
                        control_params.v_black_mv_sensor1 = (uint16_t)v_black_mv_sensor1->valuedouble;
                    }
                    if (v_white_mv_sensor1 && cJSON_IsNumber(v_white_mv_sensor1)) {
                        control_params.v_white_mv_sensor1 = (uint16_t)v_white_mv_sensor1->valuedouble;
                    }
                    if (v_black_mv_sensor2 && cJSON_IsNumber(v_black_mv_sensor2)) {
                        control_params.v_black_mv_sensor2 = (uint16_t)v_black_mv_sensor2->valuedouble;
                    }
                    if (v_white_mv_sensor2 && cJSON_IsNumber(v_white_mv_sensor2)) {
                        control_params.v_white_mv_sensor2 = (uint16_t)v_white_mv_sensor2->valuedouble;
                    }
                    
                    // Send acknowledgment
                    cJSON *ack = cJSON_CreateObject();
                    cJSON_AddStringToObject(ack, "type", "params_updated");
                    cJSON_AddStringToObject(ack, "status", "success");
                    
                    char *ack_str = cJSON_Print(ack);
                    httpd_ws_frame_t ws_ack = {
                        .type = HTTPD_WS_TYPE_TEXT,
                        .payload = (uint8_t *)ack_str,
                        .len = strlen(ack_str),
                        .final = true
                    };
                    httpd_ws_send_frame(req, &ws_ack);
                    
                    cJSON_Delete(ack);
                    free(ack_str);
                    
                    ESP_LOGI(TAG, "Params updated - Kp: %.2f, Ki: %.2f, Kd: %.2f, Magnitude: %.2f, Direction: %.2f", 
                            control_params.kp, control_params.ki, control_params.kd, control_params.magnitude, control_params.direction);
                }
            }
        }
        
        cJSON_Delete(root);
    } else if (ws_pkt->type == HTTPD_WS_TYPE_PONG || ws_pkt->type == HTTPD_WS_TYPE_PING) {
        // Handle ping/pong
        ESP_LOGD(TAG, "Received ping/pong frame");
    }
    return ESP_OK;
}

static esp_err_t websocket_handler(httpd_req_t *req) {
    if (req->method == HTTP_GET) {
        ESP_LOGI(TAG, "WebSocket handshake");
        return ESP_OK;
    }
    
    httpd_ws_frame_t ws_pkt;
    uint8_t *buf = NULL;
    memset(&ws_pkt, 0, sizeof(httpd_ws_frame_t));
    
    // First receive frame info
    esp_err_t ret = httpd_ws_recv_frame(req, &ws_pkt, 0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "httpd_ws_recv_frame failed with %d", ret);
        return ret;
    }
    
    // Handle close frame
    if (ws_pkt.type == HTTPD_WS_TYPE_CLOSE) {
        ESP_LOGI(TAG, "WebSocket connection closed");
        return ESP_OK;
    }
    
    if (ws_pkt.len) {
        // Allocate memory for payload
        buf = calloc(1, ws_pkt.len + 1);
        if (!buf) {
            ESP_LOGE(TAG, "Failed to allocate memory for payload");
            return ESP_ERR_NO_MEM;
        }
        ws_pkt.payload = buf;
        
        // Receive the actual payload
        ret = httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to receive frame payload");
            free(buf);
            return ret;
        }
        
        // Handle the message
        ret = handle_ws_message(req, &ws_pkt);
        free(buf);
    }
    
    return ret;
}

static esp_err_t root_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, web_interface_html, strlen(web_interface_html));
    return ESP_OK;
}

esp_err_t websocket_server_init(get_pid_params_fn get_params, set_pid_params_fn set_params) {
    // Store callbacks
    get_pid_callback = get_params;
    set_pid_callback = set_params;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.lru_purge_enable = true;
    config.recv_wait_timeout = 10;  // 10 seconds timeout
    config.send_wait_timeout = 10;  // 10 seconds timeout
    
    ESP_LOGI(TAG, "Starting WebSocket server on port %d", config.server_port);
    
    if (httpd_start(&server, &config) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start HTTP server");
        return ESP_FAIL;
    }
    
    httpd_uri_t ws_uri = {
        .uri = "/ws",
        .method = HTTP_GET,
        .handler = websocket_handler,
        .is_websocket = true
    };
    httpd_register_uri_handler(server, &ws_uri);
    
    httpd_uri_t root_uri = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = root_handler
    };
    httpd_register_uri_handler(server, &root_uri);
    
    ESP_LOGI(TAG, "WebSocket server started");
    return ESP_OK;
}

esp_err_t websocket_server_stop(void) {
    if (server) {
        httpd_stop(server);
        server = NULL;
    }
    return ESP_OK;
}

void websocket_broadcast_telemetry(const char* json_data) {
    if (!server || !json_data) return;
    
    size_t clients = CONFIG_LWIP_MAX_SOCKETS;
    int client_fds[CONFIG_LWIP_MAX_SOCKETS];
    
    if (httpd_get_client_list(server, &clients, client_fds) == ESP_OK) {
        for (size_t i = 0; i < clients; i++) {
            httpd_ws_frame_t ws_pkt = {
                .type = HTTPD_WS_TYPE_TEXT,
                .payload = (uint8_t *)json_data,
                .len = strlen(json_data),
                .final = true
            };
            // Use synchronous send with error checking
            esp_err_t ret = httpd_ws_send_frame_async(server, client_fds[i], &ws_pkt);
            if (ret != ESP_OK) {
                ESP_LOGW(TAG, "Failed to send frame to client %d: %s", client_fds[i], esp_err_to_name(ret));
            }
        }
    }
}

robot_control_params_t* websocket_get_control_params(void) {
    // Update PID values using callback before returning
    if (get_pid_callback) {
        get_pid_callback(&control_params.kp, &control_params.ki, &control_params.kd);
    }
    return &control_params;
}