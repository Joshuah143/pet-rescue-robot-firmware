#include "wall_detection.h"
#include "esp_log.h"
#include "freertos/task.h"
#include "stdnoreturn.h"

#define WALL_DETECTION_THRESHOLD_LOW_MV_DEFAULT 900
#define WALL_DETECTION_THRESHOLD_HIGH_MV 2000
#define WALL_DETECTION_TASK_DELAY_MS 10
#define WALL_IR_STATE_LOW  (1 << 1)
#define WALL_IR_STATE_HIGH (1 << 2)

static const char *TAG = "wall_detection";
static TaskHandle_t wall_detection_task_handle = NULL;
static ir_sensor_t *wall_ir = NULL;
static EventGroupHandle_t event_group_handle = NULL;
static uint16_t wall_detection_threshold_low_mv = WALL_DETECTION_THRESHOLD_LOW_MV_DEFAULT;

noreturn static void wall_detection_task(void *pvParameters) {
    ESP_LOGI(TAG, "Wall detection task started");
    
    while (1) {
        ir_sensor_read(wall_ir);
        uint16_t current_mv = ir_sensor_get_mv(wall_ir);
        
        if (current_mv < wall_detection_threshold_low_mv) {
            xEventGroupClearBits(event_group_handle, WALL_IR_STATE_HIGH);
            xEventGroupSetBits(event_group_handle, WALL_IR_STATE_LOW);
            // ESP_LOGD(TAG, "Wall not detected - voltage: %d mV", current_mv);
        } else if (current_mv > WALL_DETECTION_THRESHOLD_HIGH_MV) {
            xEventGroupClearBits(event_group_handle, WALL_IR_STATE_LOW);
            xEventGroupSetBits(event_group_handle, WALL_IR_STATE_HIGH);
            // ESP_LOGD(TAG, "Wall detected - voltage: %d mV", current_mv);
        } else {
            // Voltage is in the range where we don't know if a wall is present
            // This could be due to noise or an ambiguous reading
            xEventGroupClearBits(event_group_handle, WALL_IR_STATE_LOW | WALL_IR_STATE_HIGH);
            // ESP_LOGD(TAG, "Wall detection inconclusive - voltage: %d mV", current_mv);
        }
        
        vTaskDelay(pdMS_TO_TICKS(WALL_DETECTION_TASK_DELAY_MS));
    }
}

void wall_detection_task_start(ir_sensor_t *wall_ir_sensor, EventGroupHandle_t event_group) {
    if (wall_detection_task_handle != NULL) {
        ESP_LOGW(TAG, "Wall detection task already running");
        return;
    }
    
    wall_ir = wall_ir_sensor;
    event_group_handle = event_group;
    
    xTaskCreate(wall_detection_task,
                "wall_detection",
                4096,
                NULL,
                7,
                &wall_detection_task_handle);
}

void wall_detection_task_stop(void) {
    if (wall_detection_task_handle != NULL) {
        vTaskDelete(wall_detection_task_handle);
        wall_detection_task_handle = NULL;
        ESP_LOGI(TAG, "Wall detection task stopped");
    }
}

void set_lower_threshold_wall(uint16_t threshold_mv) {
    wall_detection_threshold_low_mv = threshold_mv;
    ESP_LOGI(TAG, "Wall detection lower threshold set to %d mV", threshold_mv);
}