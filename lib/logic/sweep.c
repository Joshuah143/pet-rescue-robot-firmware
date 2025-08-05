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

esp_err_t sweep_for_pet(
    ir_sensor_t *ir1,
    ir_sensor_t *ir2,
    const float start_base_angle,
    const float end_base_angle,
    const float init_shoulder_angle, // TODO; tune and make define?
    const float init_elbow_angle, // TODO; tune and make define?
    const float init_grabber_angle, // TODO; tune and make define?
    const float extended_shoulder_angle, // TODO; tune and make define?
    const float extended_elbow_angle, // TODO; tune and make define?
    const float extended_grabber_angle, // TODO; tune and make define?
    const float sweep_step_size,
    const float detection_voltage_mv,
    const float stepback
) {
    // Error check
    if (!ir1 || !ir2) {
        ESP_LOGE(TAG, "Invalid IR sensor handle(s)");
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
    ret = arm_direct_set_base(start_base_angle);
    vTaskDelay(pdMS_TO_TICKS(1000));
    // Move to start position
    ret = arm_direct_set_all(
        start_base_angle, 
        init_shoulder_angle, 
        init_elbow_angle, 
        init_grabber_angle); // Fully open grippers
    if (ret != ESP_OK) return ret;
    vTaskDelay(pdMS_TO_TICKS(1000));

    /* <-----> 2) Sweep <-----> */
    // Compute a signed step so that we move toward end_base_angle
float signed_step = (end_base_angle >= start_base_angle)
                       ?  fabsf(step_size)   // sweep upwards
                       : -fabsf(step_size);  // sweep downwards

    // Loop until we've stepped past the end in the correct direction
    for (float angle = start_base_angle;
         (signed_step > 0.0f ? angle <= end_base_angle : angle >= end_base_angle);
         angle += signed_step)
    {
        ESP_LOGE(TAG, "Sweeping to angle: %.1f°", angle);
        ret = arm_direct_set_base(angle);
        if (ret != ESP_OK) return ret;
        vTaskDelay(pdMS_TO_TICKS(100));

        // Read and log IR
        ir_sensor_read(ir1);
        ir_sensor_read(ir2);
        const uint16_t v1 = ir_sensor_get_mv(ir1);
        const uint16_t v2 = ir_sensor_get_mv(ir2);
        ESP_LOGD(TAG, "θ=%.1f  IR1=%d mV  IR2=%d mV", angle, v1, v2);

        // IR trigger logic
        if ((float)v1 < detection_voltage_mv) {
            seen_ir1 = true;
            ESP_LOGI(TAG, "IR1 saw low at %.1f°", angle);
        }
        if ((float)v2 < detection_voltage_mv) {
            seen_ir2 = true;
            ESP_LOGI(TAG, "IR2 saw low at %.1f°", angle);
        }

        // If both sensors have triggered, grab and retract
        if (seen_ir1 && seen_ir2) {
            ESP_LOGI(TAG, "Both IRs detected — stopping sweep");

            /* 3) Re-center & Grab */
            float center_angle = angle;
            // Center arm
            ret = arm_direct_set_base(center_angle-stepback);
            if (ret != ESP_OK) return ret;
            vTaskDelay(pdMS_TO_TICKS(1000));

            // Extend arm
            ret = arm_direct_set_all(
                center_angle-stepback,
                extended_shoulder_angle,
                extended_elbow_angle,
                extended_grabber_angle   // Fully open grippers
            );
            if (ret != ESP_OK) return ret;
            vTaskDelay(pdMS_TO_TICKS(1000));

            // Close grippers
            ret = arm_direct_set_gripper(extended_grabber_angle); // Fully closed
            if (ret != ESP_OK) return ret;
            vTaskDelay(pdMS_TO_TICKS(1000));

            break;
        }
    }

    return ESP_OK;
}