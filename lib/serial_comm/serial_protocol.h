#ifndef SERIAL_PROTOCOL_H
#define SERIAL_PROTOCOL_H

#include "esp_err.h"
#include <stdbool.h>

// Protocol message types
typedef enum {
    MSG_TYPE_TELEMETRY = 0x01,
    MSG_TYPE_CONTROL = 0x02,
    MSG_TYPE_PID_PARAMS = 0x03,
    MSG_TYPE_ACK = 0x04,
    MSG_TYPE_ERROR = 0x05
} serial_msg_type_t;

// Control parameters structure (same as websocket version)
typedef struct {
    float magnitude;
    float direction;
    float drive_kp;
    float drive_ki;
    float drive_kd;
    // Arm direct servo control
    float base_servo_angle;     // Base servo angle 0-180
    float shoulder_servo_angle; // Shoulder servo angle 0-180
    float elbow_servo_angle;    // Elbow servo angle 0-180
    float gripper_servo_angle;  // Gripper servo angle 0-180
    float x_distance;
    float y_distance;
    float theta_angle;
    uint16_t v_black_mv_sensor1;
    uint16_t v_white_mv_sensor1;
    uint16_t v_black_mv_sensor2;
    uint16_t v_white_mv_sensor2;
    bool home_vertical_request;
    bool sweep_request;
    float start_base_angle;
    float end_base_angle;
    float init_shoulder_angle;
    float init_elbow_angle;
    float extended_shoulder_angle;
    float extended_elbow_angle;
    float sweep_speed;
    float detection_voltage_mv;  // Detection voltage threshold in mV
    bool game_start_request;
    bool shooter_on;           // Shooter on/off control
    float return_speed;        // Speed for turning back to line when lost (0-1)
    float off_line_magnitude;  // Forward speed when off line (0-1)
} serial_control_params_t;

// Callbacks for PID parameters
typedef void (*get_pid_params_cb)(float *kp, float *ki, float *kd);
typedef void (*set_pid_params_cb)(float kp, float ki, float kd);

// Initialize serial protocol handler
esp_err_t serial_protocol_init();

// Send telemetry data as JSON string
esp_err_t serial_protocol_send_telemetry(const char *json_str);

// Get control parameters (updated by receive task)
serial_control_params_t *serial_protocol_get_control_params(void);

// Send acknowledgment
esp_err_t serial_protocol_send_ack(uint8_t msg_type);

// Send error message
esp_err_t serial_protocol_send_error(const char *error_msg);

#endif // SERIAL_PROTOCOL_H