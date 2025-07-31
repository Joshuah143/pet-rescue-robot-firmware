#ifndef ARM_IK_CONTROL_H
#define ARM_IK_CONTROL_H

#include "esp_err.h"
#include "mg90s_servos.h"

/**
 * @brief Arm configuration for inverse kinematics control
 */
typedef struct {
    // Servo handles
    mg90s_handle_t *base_servo;      // Rotating base
    mg90s_handle_t *shoulder_servo;  // First joint (upper arm)
    mg90s_handle_t *elbow_servo;     // Second joint (forearm)
    mg90s_handle_t *gripper_servo;   // Claw gripper
    
    // Arm geometry (in mm)
    float link1_length;  // Upper arm length
    float link2_length;  // Forearm length
    
    // Joint limits (degrees)
    float base_min, base_max;
    float shoulder_min, shoulder_max;
    float elbow_min, elbow_max;
    
    // Servo calibration offsets (degrees)
    float base_offset;
    float shoulder_offset;
    float elbow_offset;
    
    // Current state (cached for efficiency)
    float current_x, current_y;
    float current_base_angle;
    float current_gripper_percent;
} arm_ik_config_t;

/**
 * @brief Initialize the arm IK control system
 * 
 * @param config Pointer to arm configuration
 * @return ESP_OK on success
 */
esp_err_t arm_ik_init(arm_ik_config_t *config);

/**
 * @brief Set arm end-effector position using inverse kinematics
 * 
 * @param x_mm X position in mm (forward/back from base)
 * @param y_mm Y position in mm (up/down from base)
 * @param base_angle_deg Base rotation angle in degrees
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if position unreachable
 */
esp_err_t arm_set_position(float x_mm, float y_mm, float base_angle_deg);

/**
 * @brief Set gripper opening
 * 
 * @param opening_percent 0 = fully closed, 100 = fully open
 * @return ESP_OK on success
 */
esp_err_t arm_set_gripper(float opening_percent);

/**
 * @brief Get current arm position (forward kinematics)
 * 
 * @param x_mm Output: X position in mm
 * @param y_mm Output: Y position in mm
 * @param base_angle_deg Output: Base angle in degrees
 * @return ESP_OK on success
 */
esp_err_t arm_get_position(float *x_mm, float *y_mm, float *base_angle_deg);

/**
 * @brief Get current gripper opening
 * 
 * @param opening_percent Output: Current gripper opening (0-100)
 * @return ESP_OK on success
 */
esp_err_t arm_get_gripper(float *opening_percent);

/**
 * @brief Set joint angles directly (for testing/calibration)
 * 
 * @param base_deg Base servo angle
 * @param shoulder_deg Shoulder servo angle
 * @param elbow_deg Elbow servo angle
 * @return ESP_OK on success
 */
esp_err_t arm_set_joints(float base_deg, float shoulder_deg, float elbow_deg);

/**
 * @brief Check if a position is reachable
 * 
 * @param x_mm X position to check
 * @param y_mm Y position to check
 * @return true if position is reachable, false otherwise
 */
bool arm_is_reachable(float x_mm, float y_mm);

#endif // ARM_IK_CONTROL_H  