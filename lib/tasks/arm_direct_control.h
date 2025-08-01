#ifndef ARM_DIRECT_CONTROL_H
#define ARM_DIRECT_CONTROL_H

#include "esp_err.h"
#include "mg90s_servos.h"

/**
 * @brief Simple direct servo control for arm
 * This provides direct angle control for each servo without IK
 */

typedef struct {
    mg90s_handle_t *base_servo;
    mg90s_handle_t *shoulder_servo;
    mg90s_handle_t *elbow_servo;
    mg90s_handle_t *gripper_servo;
    float last_base_set_angle;     // Last set base angle
    float last_shoulder_set_angle; // Last set shoulder angle
    float last_elbow_set_angle;    // Last set elbow angle
    float last_gripper_set_angle;  // Last set gripper angle
} arm_direct_config_t;

/**
 * @brief Initialize direct arm control
 */
esp_err_t arm_direct_init(arm_direct_config_t *config);

/**
 * @brief Set all servo angles directly
 * 
 * @param base_angle Base servo angle (0-180)
 * @param shoulder_angle Shoulder servo angle (0-180)
 * @param elbow_angle Elbow servo angle (0-180)
 * @param gripper_angle Gripper servo angle (0-180)
 */
esp_err_t arm_direct_set_all(float base_angle, float shoulder_angle, 
                             float elbow_angle, float gripper_angle);

/**
 * @brief Set individual servo angles
 */
esp_err_t arm_direct_set_base(float angle);
esp_err_t arm_direct_set_shoulder(float angle);
esp_err_t arm_direct_set_elbow(float angle);
esp_err_t arm_direct_set_gripper(float angle);

/**
 * @brief Get current servo angles
 */
esp_err_t arm_direct_get_angles(float *base, float *shoulder, float *elbow, float *gripper);

#endif // ARM_DIRECT_CONTROL_H