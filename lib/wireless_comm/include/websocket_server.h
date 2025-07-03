#ifndef WEBSOCKET_SERVER_H
#define WEBSOCKET_SERVER_H

#include "esp_http_server.h"

typedef struct {
    float kp;
    float ki;
    float magnitude;
    float direction;
} robot_control_params_t;

esp_err_t websocket_server_init(void);
esp_err_t websocket_server_stop(void);
void websocket_broadcast_telemetry(const char* json_data);
robot_control_params_t* websocket_get_control_params(void);

#endif // WEBSOCKET_SERVER_H