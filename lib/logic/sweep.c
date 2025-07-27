//
// Created by Joshua Himmens on 2025-07-25.
//

#include "sweep.h"
#include "arm_control.h"
#include "irs.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "sweep";

esp_err_t sweep_for_pet(
    ir_sensor_t *ir1,
    ir_sensor_t *ir2,
    const float start_angle,
    const float end_angle,
    const float arm_extension,
    const float sweep_speed
    ) {
    
    if (!ir1 || !ir2) {
        ESP_LOGE(TAG, "Invalid IR sensor handles");
        return ESP_ERR_INVALID_ARG;
    }
    
    if (start_angle >= end_angle) {
        ESP_LOGE(TAG, "Invalid angle range: start_angle must be less than end_angle");
        return ESP_ERR_INVALID_ARG;
    }
    
    ESP_LOGI(TAG, "Starting sweep from %.1f to %.1f degrees", start_angle, end_angle);
    
    // Set initial arm extension
    esp_err_t ret = set_claw_extension(arm_extension);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set arm extension: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Open claw before sweep
    ret = set_claw_grab(0); // 0 degrees = open
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open claw: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Calculate step size based on sweep speed (degrees per iteration)
    float step_size = sweep_speed;
    float current_angle = start_angle;
    
    // Sweep from start to end angle
    while (current_angle <= end_angle) {
        // Set arm angle
        ret = set_arm_angle(current_angle);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to set arm angle to %.1f: %s", 
                     current_angle, esp_err_to_name(ret));
            return ret;
        }
        
        // Read IR sensors
        ir_sensor_read(ir1);
        ir_sensor_read(ir2);
        
        // Check if second IR sensor detects something (low voltage = detection)
        // Assuming pets are detected when voltage drops below a threshold
        uint16_t ir2_voltage = ir_sensor_get_mv(ir2);
        ESP_LOGD(TAG, "Angle: %.1f, IR2 voltage: %d mV", current_angle, ir2_voltage);
        
        // Detection threshold - adjust based on testing
        const uint16_t DETECTION_THRESHOLD_MV = 1000; // Voltage below this indicates detection
        
        if (ir2_voltage < DETECTION_THRESHOLD_MV) {
            ESP_LOGI(TAG, "Pet detected at angle %.1f degrees! IR2 voltage: %d mV", 
                     current_angle, ir2_voltage);
            
            // Extend arm an extra 15 degrees
            float final_angle = current_angle + 15.0f;
            
            // Ensure we don't exceed the end angle limit
            if (final_angle > end_angle) {
                final_angle = end_angle;
            }
            
            ESP_LOGI(TAG, "Extending arm to %.1f degrees", final_angle);
            ret = set_arm_angle(final_angle);
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "Failed to extend arm: %s", esp_err_to_name(ret));
                return ret;
            }
            
            // Wait for arm to reach position
            vTaskDelay(pdMS_TO_TICKS(500));
            
            // Close claw to grab pet
            ESP_LOGI(TAG, "Closing claw to grab pet");
            ret = set_claw_grab(180); // 180 degrees = closed
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "Failed to close claw: %s", esp_err_to_name(ret));
                return ret;
            }
            
            // Wait for claw to close
            vTaskDelay(pdMS_TO_TICKS(500));
            
            ESP_LOGI(TAG, "Pet grabbed successfully!");
            return ESP_OK;
        }
        
        // Increment angle for next iteration
        current_angle += step_size;
        
        // Small delay between movements
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    
    ESP_LOGW(TAG, "Sweep completed without detecting any pet");
    return ESP_OK;
}
