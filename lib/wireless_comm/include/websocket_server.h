#ifndef WEBSOCKET_SERVER_H
#define WEBSOCKET_SERVER_H

#include "esp_http_server.h"

// Callback function types
typedef void (*get_pid_params_fn)(float *kp, float *ki, float *kd);
typedef void (*set_pid_params_fn)(float kp, float ki, float kd);

typedef struct {
    float kp;
    float ki;
    float kd;
    float magnitude;
    float direction;
    uint16_t v_black_mv_sensor1;
    uint16_t v_white_mv_sensor1;
    uint16_t v_black_mv_sensor2;
    uint16_t v_white_mv_sensor2;
} robot_control_params_t;

esp_err_t websocket_server_init(get_pid_params_fn get_params, set_pid_params_fn set_params);
esp_err_t websocket_server_stop(void);
void websocket_broadcast_telemetry(const char *json_data);
robot_control_params_t *websocket_get_control_params(void);

#endif // WEBSOCKET_SERVER_H