#ifndef DRIVE_SYSTEM_H
#define DRIVE_SYSTEM_H

#include "esp_err.h"
#include "h_bridge.h"
#include "pid.h"
#include "irs.h"
#include <stdbool.h>

// Type definitions
typedef struct {
    PID *pid_controller;
    h_bridge_handle_t *motors;
    float *magnitude;
    bool *motor_enable;
    uint32_t sample_period_ms;
    ir_sensor_t ir1;
    ir_sensor_t ir2;
    ir_sensor_t left_detection_ir;
    ir_sensor_t right_detection_ir;
    SemaphoreHandle_t speed_mutex;
    float *return_speed;        // Speed for turning back to line when lost
    float *off_line_magnitude;  // Forward speed when off line
} drive_sys_params_t;

typedef enum {
    LEFT_LINE_STATE,
    RIGHT_LINE_STATE,
} line_follow_state_t;

typedef enum {
    ON_LINE_STATE,
    OFF_LINE_STATE,
} on_line_state_t;

// Initialize the drive system for line following
// Parameters:
//   pid_controller - PID controller for direction control (Kd will be set to 0)
//   get_line_position - Function to read line position (-ve = left, +ve = right, 0 = center)
//   motors - Motor control handle
//   magnitude - Pointer to global speed magnitude variable
//   motor_enable - Pointer to global motor enable flag
//   sample_period_ms - Sample period in milliseconds
TaskHandle_t drive_sys_init(drive_sys_params_t *drive_sys_param);

// Example sensor function (implement your own based on hardware)
float example_line_sensor_input(void);

// Get the current PID controller instance
// Returns pointer to the PID controller, or NULL if not initialized
PID *drive_system_get_pid_controller(void);

// Get current motor magnitude value
float drive_system_get_magnitude(void);

line_follow_state_t get_line_state(void);

void set_line_state(line_follow_state_t s);

void set_drive_speed(float speed);

on_line_state_t get_on_line_state(void);

#endif // DRIVE_SYSTEM_H