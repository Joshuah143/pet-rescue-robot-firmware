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
#include "arm_direct_control.h"

static const char *TAG = "sweep";

#define SWEEP_OFFSET_DEG 10

#define EXTEND_SHOULDER_DEG 45
#define DETECTION_THRESH_MV 100

esp_err_t sweep_for_pet(
    ir_sensor_t *ir1,
    ir_sensor_t *ir2,
    const float start_base_angle,
    const float end_base_angle,
    const float init_shoulder_angle, // TODO; tune and make define?
    const float init_elbow_angle, // TODO; tune and make define?
    const float extended_shoulder_angle, // TODO; tune and make define?
    const float extended_elbow_angle, // TODO; tune and make define?
    const float sweep_step_size
) {
    // Error check
    if (!ir1 || !ir2) {
        ESP_LOGE(TAG, "Invalid IR sensor handle(s)");
        return ESP_ERR_INVALID_ARG;
    }
    if (start_base_angle >= end_base_angle) {
        ESP_LOGE(TAG, "Bad angle range: %.1f ≥ %.1f", start_base_angle, end_base_angle);
        return ESP_ERR_INVALID_ARG;
    }
    // Init constants
    esp_err_t ret;
    bool seen_ir1 = false;
    bool seen_ir2 = false;
    const float step_size = sweep_step_size;
    
    ESP_LOGI(TAG, "Starting sweep: [%.1f → %.1f] @ %.1f°/step",
             start_base_angle, end_base_angle, step_size);

    /* <-----> 1) Prep <-----> */
    // Move to start position
    ret = arm_direct_set_all(
        start_base_angle, 
        init_shoulder_angle, 
        init_elbow_angle, 
        180.0f); // Fully open grippers 
    if (ret != ESP_OK) return ret;
    vTaskDelay(pdMS_TO_TICKS(1000));

    /* <-----> 2) Sweep <-----> */
    for (float angle = start_base_angle; angle <= end_base_angle; angle += step_size) {
        ret = arm_direct_set_base(angle);
        if (ret != ESP_OK) return ret;
        vTaskDelay(pdMS_TO_TICKS(100));
        // Read and log IR
        ir_sensor_read(ir1);
        ir_sensor_read(ir2);
        uint16_t v1 = ir_sensor_get_mv(ir1), 
                 v2 = ir_sensor_get_mv(ir2);
        ESP_LOGD(TAG, "θ=%.1f  IR1=%d mV  IR2=%d mV", angle, v1, v2);
        // IR trigger logic
        if (!seen_ir1 && v1 < DETECTION_THRESH_MV) {
            seen_ir1 = true;
            ESP_LOGI(TAG, "IR1 saw low at %.1f°", angle);
        }
        if (!seen_ir2 && v2 < DETECTION_THRESH_MV) {
            seen_ir2 = true;
            ESP_LOGI(TAG, "IR2 saw low at %.1f°", angle);
        }
        // IR detection logic
        if (seen_ir1 && seen_ir2) {
            ESP_LOGI(TAG, "Both IRs detected — stopping sweep");

            /* <-----> 3) Re-center & Grab <-----> */
            // Center arm
            ret = arm_direct_set_base(angle - SWEEP_OFFSET_DEG);
            if (ret != ESP_OK) return ret;
            vTaskDelay(pdMS_TO_TICKS(1000));
            // Extend arm
            ret = arm_direct_set_all(
                angle - SWEEP_OFFSET_DEG, 
                extended_shoulder_angle,
                extended_elbow_angle, 
                180.0f); // Fully open grippers
            if (ret != ESP_OK) return ret;
            vTaskDelay(pdMS_TO_TICKS(1000));
            // Close grippers
            ret = arm_direct_set_gripper(0.0f); // Fully closed grippers
            if (ret != ESP_OK) return ret;
            vTaskDelay(pdMS_TO_TICKS(1000));

            /* <-----> 4) Retract to Safe Position <-----> */
            ret = arm_direct_set_all(
                angle - SWEEP_OFFSET_DEG, 
                init_shoulder_angle,
                init_elbow_angle, 
                0.0f); // Fully closed grippers
            if (ret != ESP_OK) return ret;
            vTaskDelay(pdMS_TO_TICKS(1000));
            break;
        }
    }

    return ESP_OK;
}