#include "arm_direct_control.h"
#include "esp_log.h"

static const char *TAG = "arm_direct";

// Static storage for configuration
static arm_direct_config_t *arm_config = NULL;

// Current angles (for tracking)
static float current_base = 90.0f;
static float current_shoulder = 90.0f;
static float current_elbow = 90.0f;
static float current_gripper = 90.0f;

esp_err_t arm_direct_init(arm_direct_config_t *config) {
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
    
    // Set all servos to center position (90 degrees)
    const esp_err_t ret = arm_direct_set_all(90.0f, 90.0f, 90.0f, 90.0f);
    
    ESP_LOGI(TAG, "Arm direct control initialized");
    
    return ret;
}

esp_err_t arm_direct_set_all(const float base_angle, const float shoulder_angle,
                             const float elbow_angle, const float gripper_angle) {
    if (!arm_config) {
        ESP_LOGE(TAG, "Arm not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    esp_err_t ret = ESP_OK;
    
    // Set each servo
    ret |= arm_direct_set_base(base_angle);
    ret |= arm_direct_set_shoulder(shoulder_angle);
    ret |= arm_direct_set_elbow(elbow_angle);
    ret |= arm_direct_set_gripper(gripper_angle);
    
    // if (ret == ESP_OK) {
    //     ESP_LOGI(TAG, "Set angles - B:%.1f° S:%.1f° E:%.1f° G:%.1f°",
    //              base_angle, shoulder_angle, elbow_angle, gripper_angle);
    // }
    
    return ret;
}

esp_err_t arm_direct_set_base(float angle) {
    if (!arm_config) {
        return ESP_ERR_INVALID_STATE;
    }
    
    // Clamp to valid range
    angle = (angle < 0.0f) ? 0.0f : (angle > 180.0f) ? 180.0f : angle; // Jack's Note: redundant
    
    esp_err_t ret = mg90s_set_angle(arm_config->base_servo, angle);
    if (ret == ESP_OK) {
        current_base = angle;
    }


    
    return ret;
}

esp_err_t arm_direct_set_shoulder(float angle) {
    if (!arm_config) {
        return ESP_ERR_INVALID_STATE;
    }
    
    // Clamp to valid range
    angle = (angle < 0.0f) ? 0.0f : (angle > 180.0f) ? 180.0f : angle;
    
    esp_err_t ret = mg90s_set_angle(arm_config->shoulder_servo, angle);
    if (ret == ESP_OK) {
        current_shoulder = angle;
    }
    
    return ret;
}

esp_err_t arm_direct_set_elbow(float angle) {
    if (!arm_config) {
        return ESP_ERR_INVALID_STATE;
    }
    
    // Clamp to valid range
    angle = (angle < 0.0f) ? 0.0f : (angle > 180.0f) ? 180.0f : angle;
    
    esp_err_t ret = mg90s_set_angle(arm_config->elbow_servo, angle);
    if (ret == ESP_OK) {
        current_elbow = angle;
    }
    
    return ret;
}

esp_err_t arm_direct_set_gripper(float angle) {
    if (!arm_config) {
        return ESP_ERR_INVALID_STATE;
    }
    
    // Clamp to valid range
    angle = (angle < 0.0f) ? 0.0f : (angle > 180.0f) ? 180.0f : angle;
    
    esp_err_t ret = mg90s_set_angle(arm_config->gripper_servo, angle);
    if (ret == ESP_OK) {
        current_gripper = angle;
    }
    
    return ret;
}

esp_err_t arm_direct_get_angles(float *base, float *shoulder, float *elbow, float *gripper) {
    if (!arm_config) {
        return ESP_ERR_INVALID_STATE;
    }
    
    if (base) *base = current_base;
    if (shoulder) *shoulder = current_shoulder;
    if (elbow) *elbow = current_elbow;
    if (gripper) *gripper = current_gripper;
    
    return ESP_OK;
}