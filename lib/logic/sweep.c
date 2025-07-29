//
// Created by Joshua Himmens on 2025-07-25.
//

#include "sweep.h"
#include "arm_ik_control.h"
#include "irs.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "math.h"

static const char *TAG = "sweep";

esp_err_t sweep_for_pet(
    ir_sensor_t *ir1,
    ir_sensor_t *ir2,
    const float start_angle,
    const float end_angle,
    const float initial_extension,
    const float sweep_speed
) {
    if (!ir1 || !ir2) {
        ESP_LOGE(TAG, "Invalid IR sensor handle(s)");
        return ESP_ERR_INVALID_ARG;
    }
    if (start_angle >= end_angle) {
        ESP_LOGE(TAG, "Bad angle range: %.1f ≥ %.1f", start_angle, end_angle);
        return ESP_ERR_INVALID_ARG;
    }

    const uint16_t DETECTION_THRESHOLD_MV = 100;    // < this = “see” pet
    const float  EXTENSION_STEP         = 30.0f;    // extra extension
    bool seen_ir1 = false;
    bool seen_ir2 = false;
    const float step_size = sweep_speed;
    esp_err_t ret;

    ESP_LOGI(TAG, "Starting sweep: [%.1f → %.1f] @ %.1f°/step",
             start_angle, end_angle, step_size);

    // 1) Prep: extend arm and open gripper
    // Convert extension distance to x,y coordinates
    float x_pos = initial_extension;  // Extension is forward distance
    float y_pos = 50.0f;  // Fixed height for sweep
    
    ret = arm_set_gripper(100.0f);  // 100% = fully open
    if (ret != ESP_OK) return ret;

    // Move to start position
    ret = arm_set_position(x_pos, y_pos, start_angle);
    if (ret != ESP_OK) return ret;
    vTaskDelay(pdMS_TO_TICKS(1000));

    // 2) Sweep
    for (float angle = start_angle; angle <= end_angle; angle += step_size) {
        ret = arm_set_position(x_pos, y_pos, angle);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to move to angle %.1f: %s",
                     angle, esp_err_to_name(ret));
            return ret;
        }
        vTaskDelay(pdMS_TO_TICKS(100));

        ir_sensor_read(ir1);
        ir_sensor_read(ir2);
        uint16_t v1 = ir_sensor_get_mv(ir1),
                 v2 = ir_sensor_get_mv(ir2);
        ESP_LOGD(TAG, "θ=%.1f  IR1=%d mV  IR2=%d mV", angle, v1, v2);

        if (!seen_ir1 && v1 < DETECTION_THRESHOLD_MV) {
            seen_ir1 = true;
            ESP_LOGI(TAG, "IR1 saw low at %.1f°", angle);
        }
        if (!seen_ir2 && v2 < DETECTION_THRESHOLD_MV) {
            seen_ir2 = true;
            ESP_LOGI(TAG, "IR2 saw low at %.1f°", angle);
        }

        if (seen_ir1 && seen_ir2) {
            ESP_LOGI(TAG, "Both IRs detected — stopping sweep.");
            break;
        }
    }

    // 3) Grab sequence
    float new_x = fmin(x_pos + EXTENSION_STEP, 180.0f);
    ESP_LOGI(TAG, "Extending arm to %.1fmm for grab", new_x);
    // Get current angle
    float current_base_angle;
    arm_get_position(NULL, NULL, &current_base_angle);
    
    ret = arm_set_position(new_x, y_pos, current_base_angle);
    if (ret != ESP_OK) return ret;
    vTaskDelay(pdMS_TO_TICKS(500));

    ESP_LOGI(TAG, "Closing gripper");
    ret = arm_set_gripper(0.0f);     // 0% = fully closed
    if (ret != ESP_OK) return ret;
    vTaskDelay(pdMS_TO_TICKS(500));

    // 4) Lift to higher position
    ESP_LOGI(TAG, "Raising arm to 150mm height");
    ret = arm_set_position(new_x, 150.0f, current_base_angle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to raise arm: %s", esp_err_to_name(ret));
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(500));

    ESP_LOGI(TAG, "Pet grab sequence complete");
    return ESP_OK;
}