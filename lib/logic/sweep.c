//
// Created by Joshua Himmens on 2025-07-25.
//

#include "sweep.h"
#include "arm_control.h"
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

    const uint16_t DETECTION_THRESHOLD_MV = 1500;    // < this = “see” pet
    const float  EXTENSION_STEP         = 30.0f;    // extra extension
    bool seen_ir1 = false;
    bool seen_ir2 = false;
    const float step_size = sweep_speed;
    esp_err_t ret;

    ESP_LOGI(TAG, "Starting sweep: [%.1f → %.1f] @ %.1f°/step",
             start_angle, end_angle, step_size);

    // 1) Prep: extend and open claw
    ret = set_claw_extension(initial_extension);
    if (ret != ESP_OK) return ret;

    ret = set_claw_grab(180);  // 180 = fully open
    if (ret != ESP_OK) return ret;

    set_arm_angle(start_angle);
    vTaskDelay(1000);
    set_arm_height(0);
    vTaskDelay(2000);

    // 2) Sweep
    for (float angle = start_angle; angle <= end_angle; angle += step_size) {
        ret = set_arm_angle(angle);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to angle → %.1f: %s",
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
    float new_ext = fmin(initial_extension + EXTENSION_STEP, 180.0f);
    ESP_LOGI(TAG, "Extending arm to %.1f° for grab", new_ext);
    ret = set_claw_extension(new_ext);
    if (ret != ESP_OK) return ret;
    vTaskDelay(pdMS_TO_TICKS(500));

    ESP_LOGI(TAG, "Closing claw");
    ret = set_claw_grab(0);     // 0 = fully closed
    if (ret != ESP_OK) return ret;
    vTaskDelay(pdMS_TO_TICKS(500));

    // 4) Lift to height 4000
    ESP_LOGI(TAG, "Raising to height 4000");
    ret = set_arm_height(4000);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set height: %s", esp_err_to_name(ret));
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(500));

    ESP_LOGI(TAG, "Pet grab sequence complete");
    return ESP_OK;
}