#include "arm_ik_control.h"
#include "esp_log.h"
#include <math.h>

static const char *TAG = "arm_ik_control";

// Static storage for configuration
static arm_ik_config_t *arm_config = NULL;

// Helper macros
#define DEG_TO_RAD(x) ((x) * M_PI / 180.0f)
#define RAD_TO_DEG(x) ((x) * 180.0f / M_PI)

/**
 * @brief Solve inverse kinematics for 2-link planar arm
 * 
 * @param x Target x position
 * @param y Target y position
 * @param l1 Length of first link
 * @param l2 Length of second link
 * @param theta1 Output: Shoulder angle (radians)
 * @param theta2 Output: Elbow angle (radians)
 * @param use_elbow_up Use elbow-up configuration if true
 * @return true if solution exists, false if unreachable
 */
static bool solve_ik_2link(float x, float y, float l1, float l2, 
                          float *theta1, float *theta2, bool use_elbow_up) {
    // Calculate distance to target
    float d = sqrtf(x * x + y * y);
    
    // Check if target is reachable
    if (d > (l1 + l2) || d < fabsf(l1 - l2)) {
        return false;
    }
    
    // Calculate elbow angle using law of cosines
    float cos_theta2 = (x * x + y * y - l1 * l1 - l2 * l2) / (2 * l1 * l2);
    
    // Clamp to valid range to handle numerical errors
    cos_theta2 = fmaxf(-1.0f, fminf(1.0f, cos_theta2));
    
    // Calculate elbow angle (two solutions: elbow up/down)
    if (use_elbow_up) {
        *theta2 = acosf(cos_theta2);
    } else {
        *theta2 = -acosf(cos_theta2);
    }
    
    // Calculate shoulder angle
    float k1 = l1 + l2 * cosf(*theta2);
    float k2 = l2 * sinf(*theta2);
    *theta1 = atan2f(y, x) - atan2f(k2, k1);
    
    return true;
}

esp_err_t arm_ik_init(arm_ik_config_t *config) {
    if (!config) {
        ESP_LOGE(TAG, "Invalid configuration pointer");
        return ESP_ERR_INVALID_ARG;
    }
    
    // Validate servo handles
    if (!config->base_servo || !config->shoulder_servo || 
        !config->elbow_servo || !config->gripper_servo) {
        ESP_LOGE(TAG, "Invalid servo handles");
        return ESP_ERR_INVALID_ARG;
    }
    
    // Store configuration
    arm_config = config;
    
    ESP_LOGI(TAG, "Arm IK control initialized - L1: %.1fmm, L2: %.1fmm", 
             config->link1_length, config->link2_length);
    
    return ESP_OK;
}

esp_err_t arm_set_position(float x_mm, float y_mm, float base_angle_deg) {
    if (!arm_config) {
        ESP_LOGE(TAG, "Arm not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    // Check if position is reachable
    if (!arm_is_reachable(x_mm, y_mm)) {
        ESP_LOGE(TAG, "Position (%.1f, %.1f) is unreachable. Link Length1 = %.1f, Link Length 2 = %.1f", x_mm, y_mm, arm_config->link1_length, arm_config->link2_length);
        return ESP_ERR_INVALID_ARG;
    }
    
    // Check base angle limits
    if (base_angle_deg < arm_config->base_min || base_angle_deg > arm_config->base_max) {
        ESP_LOGE(TAG, "Base angle %.1f out of range [%.1f, %.1f]", 
                 base_angle_deg, arm_config->base_min, arm_config->base_max);
        return ESP_ERR_INVALID_ARG;
    }
    
    // Solve inverse kinematics
    float theta1_rad, theta2_rad;
    bool use_elbow_up = true;  // Prefer elbow-up configuration
    
    if (!solve_ik_2link(x_mm, y_mm, arm_config->link1_length, arm_config->link2_length,
                       &theta1_rad, &theta2_rad, use_elbow_up)) {
        ESP_LOGE(TAG, "IK solution failed for position (%.1f, %.1f)", x_mm, y_mm);
        return ESP_ERR_INVALID_ARG;
    }
    
    // Convert to degrees
    float shoulder_deg = RAD_TO_DEG(theta1_rad);
    float elbow_deg = RAD_TO_DEG(theta2_rad);
    
    // Apply calibration offsets
    shoulder_deg += arm_config->shoulder_offset;
    elbow_deg += arm_config->elbow_offset;
    base_angle_deg += arm_config->base_offset;
    
    // Check joint limits
    if (shoulder_deg < arm_config->shoulder_min || shoulder_deg > arm_config->shoulder_max) {
        ESP_LOGE(TAG, "Shoulder angle %.1f out of range [%.1f, %.1f]", 
                 shoulder_deg, arm_config->shoulder_min, arm_config->shoulder_max);
        return ESP_ERR_INVALID_ARG;
    }
    
    if (elbow_deg < arm_config->elbow_min || elbow_deg > arm_config->elbow_max) {
        ESP_LOGE(TAG, "Elbow angle %.1f out of range [%.1f, %.1f]", 
                 elbow_deg, arm_config->elbow_min, arm_config->elbow_max);
        return ESP_ERR_INVALID_ARG;
    }
    
    // Set servo positions
    esp_err_t ret = ESP_OK;
    ret |= mg90s_set_angle(arm_config->base_servo, base_angle_deg);
    ret |= mg90s_set_angle(arm_config->shoulder_servo, shoulder_deg);
    ret |= mg90s_set_angle(arm_config->elbow_servo, elbow_deg);
    
    if (ret == ESP_OK) {
        // Update cached position
        arm_config->current_x = x_mm;
        arm_config->current_y = y_mm;
        arm_config->current_base_angle = base_angle_deg - arm_config->base_offset;
        
        ESP_LOGI(TAG, "Moved to (%.1f, %.1f, %.1f°) - Joints: B:%.1f° S:%.1f° E:%.1f°",
                 x_mm, y_mm, base_angle_deg, base_angle_deg, shoulder_deg, elbow_deg);
    }
    
    return ret;
}

esp_err_t arm_set_gripper(float opening_percent) {
    if (!arm_config) {
        ESP_LOGE(TAG, "Arm not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    // Clamp to valid range
    opening_percent = fmaxf(0.0f, fminf(100.0f, opening_percent));
    
    // Map percentage to servo angle (example: 0% = 0°, 100% = 90°)
    float servo_angle = opening_percent * 0.9f;  // 0-90 degree range
    
    esp_err_t ret = mg90s_set_angle(arm_config->gripper_servo, servo_angle);
    
    if (ret == ESP_OK) {
        arm_config->current_gripper_percent = opening_percent;
    }
    
    return ret;
}

esp_err_t arm_get_position(float *x_mm, float *y_mm, float *base_angle_deg) {
    if (!arm_config) {
        return ESP_ERR_INVALID_STATE;
    }
    
    if (x_mm) *x_mm = arm_config->current_x;
    if (y_mm) *y_mm = arm_config->current_y;
    if (base_angle_deg) *base_angle_deg = arm_config->current_base_angle;
    
    return ESP_OK;
}

esp_err_t arm_get_gripper(float *opening_percent) {
    if (!arm_config) {
        return ESP_ERR_INVALID_STATE;
    }
    
    if (opening_percent) *opening_percent = arm_config->current_gripper_percent;
    
    return ESP_OK;
}

esp_err_t arm_set_joints(float base_deg, float shoulder_deg, float elbow_deg) {
    if (!arm_config) {
        return ESP_ERR_INVALID_STATE;
    }
    
    // Apply offsets
    base_deg += arm_config->base_offset;
    shoulder_deg += arm_config->shoulder_offset;
    elbow_deg += arm_config->elbow_offset;
    
    // Set servo positions
    esp_err_t ret = ESP_OK;
    ret |= mg90s_set_angle(arm_config->base_servo, base_deg);
    ret |= mg90s_set_angle(arm_config->shoulder_servo, shoulder_deg);
    ret |= mg90s_set_angle(arm_config->elbow_servo, elbow_deg);
    
    if (ret == ESP_OK) {
        // Calculate forward kinematics to update cached position
        float theta1 = DEG_TO_RAD(shoulder_deg - arm_config->shoulder_offset);
        float theta2 = DEG_TO_RAD(elbow_deg - arm_config->elbow_offset);
        
        arm_config->current_x = arm_config->link1_length * cosf(theta1) + 
                               arm_config->link2_length * cosf(theta1 + theta2);
        arm_config->current_y = arm_config->link1_length * sinf(theta1) + 
                               arm_config->link2_length * sinf(theta1 + theta2);
        arm_config->current_base_angle = base_deg - arm_config->base_offset;
        
        ESP_LOGI(TAG, "Set joints - B:%.1f° S:%.1f° E:%.1f°", base_deg, shoulder_deg, elbow_deg);
    }
    
    return ret;
}

bool arm_is_reachable(const float x_mm, const float y_mm) {
    if (!arm_config) {
        return false;
    }
    
    float d = sqrtf(x_mm * x_mm + y_mm * y_mm);
    float max_reach = arm_config->link1_length + arm_config->link2_length;
    float min_reach = fabsf(arm_config->link1_length - arm_config->link2_length);
    
    return (d <= max_reach && d >= min_reach);
}