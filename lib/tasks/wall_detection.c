#include "wall_detection.h"
#include "esp_log.h"
#include "freertos/task.h"
#include "stdnoreturn.h"

#define WALL_DETECTION_THRESHOLD_LOW_MV_DEFAULT 900
#define WALL_DETECTION_THRESHOLD_HIGH_MV 2000
#define WALL_DETECTION_TASK_DELAY_MS 10
#define WALL_IR_STATE_LOW  (1 << 1)
#define WALL_IR_STATE_HIGH (1 << 2)
#define LEFT_IR_STATE_LOW (1 << 3)
#define RIGHT_IR_STATE_LOW (1 << 4)
#define LEFT_IR_STATE_HIGH (1 << 5)
#define RIGHT_IR_STATE_HIGH (1 << 6)

static const char *TAG = "wall_detection";
static TaskHandle_t wall_detection_task_handle = NULL;
static ir_sensor_t *wall_ir = NULL;
static ir_sensor_t *left_ir = NULL;
static ir_sensor_t *right_ir = NULL;
static EventGroupHandle_t event_group_handle = NULL;

static uint16_t wall_detection_threshold_low_mv = WALL_DETECTION_THRESHOLD_LOW_MV_DEFAULT;
static uint16_t left_detection_threshold_low_mv = 300;
static uint16_t right_detection_threshold_low_mv = 300;
static uint16_t right_detection_threshold_high_mv = 2900;
static uint16_t left_detection_threshold_high_mv = 2900;


noreturn static void wall_detection_task(void *pvParameters) {
    ESP_LOGI(TAG, "Wall detection task started");
    
    while (1) {
        ir_sensor_read(wall_ir);
        ir_sensor_read(left_ir);
        ir_sensor_read(right_ir);
        const uint16_t current_mv_wall = ir_sensor_get_mv(wall_ir);
        const uint16_t current_mv_left = ir_sensor_get_mv(left_ir);
        const uint16_t current_mv_right = ir_sensor_get_mv(right_ir);
        
        if (current_mv_wall < wall_detection_threshold_low_mv) {
            xEventGroupClearBits(event_group_handle, WALL_IR_STATE_HIGH);
            xEventGroupSetBits(event_group_handle, WALL_IR_STATE_LOW);
        } else if (current_mv_wall >= WALL_DETECTION_THRESHOLD_HIGH_MV) {
            xEventGroupClearBits(event_group_handle, WALL_IR_STATE_LOW);
            xEventGroupSetBits(event_group_handle, WALL_IR_STATE_HIGH);
        }

        if (current_mv_left < left_detection_threshold_low_mv) {
            xEventGroupSetBits(event_group_handle, LEFT_IR_STATE_LOW);
        } else {
            xEventGroupClearBits(event_group_handle, LEFT_IR_STATE_LOW);
        }

        if (current_mv_right < right_detection_threshold_low_mv) {
            xEventGroupSetBits(event_group_handle, RIGHT_IR_STATE_LOW);
        } else {
            xEventGroupClearBits(event_group_handle, RIGHT_IR_STATE_LOW);
        }

        if (current_mv_right > right_detection_threshold_high_mv) {
            xEventGroupSetBits(event_group_handle, RIGHT_IR_STATE_HIGH);
        } else {
            xEventGroupClearBits(event_group_handle, RIGHT_IR_STATE_HIGH);
        }
        if (current_mv_left > left_detection_threshold_high_mv) {
            xEventGroupSetBits(event_group_handle, LEFT_IR_STATE_HIGH);
        } else {
            xEventGroupClearBits(event_group_handle, LEFT_IR_STATE_HIGH);
        }
        
        vTaskDelay(pdMS_TO_TICKS(WALL_DETECTION_TASK_DELAY_MS));
    }
}

void wall_detection_task_start(ir_sensor_t *wall_ir_sensor, ir_sensor_t *left_claw_ir, ir_sensor_t *right_claw_ir, EventGroupHandle_t event_group) {
    if (wall_detection_task_handle != NULL) {
        ESP_LOGW(TAG, "Wall detection task already running");
        return;
    }
    
    wall_ir = wall_ir_sensor;
    left_ir = left_claw_ir;
    right_ir = right_claw_ir;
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

void set_lower_threshold_wall(const uint16_t threshold_mv) {
    wall_detection_threshold_low_mv = threshold_mv;
    ESP_LOGI(TAG, "Wall detection lower threshold set to %d mV", threshold_mv);
}

void set_lower_threshold_left(const uint16_t threshold_mv) {
    left_detection_threshold_low_mv = threshold_mv;
    ESP_LOGI(TAG, "Left detection lower threshold set to %d mV", threshold_mv);
}

void set_lower_threshold_right(const uint16_t threshold_mv) {
    right_detection_threshold_low_mv = threshold_mv;
    ESP_LOGI(TAG, "Right detection lower threshold set to %d mV", threshold_mv);
}

void set_upper_threshold_left(const uint16_t threshold_mv) {
    left_detection_threshold_high_mv = threshold_mv;
    ESP_LOGI(TAG, "Left detection upper threshold set to %d mV", threshold_mv);
}

void set_upper_threshold_right(const uint16_t threshold_mv) {
    right_detection_threshold_high_mv = threshold_mv;
    ESP_LOGI(TAG, "Right detection upper threshold set to %d mV", threshold_mv);
}

