#ifndef WALL_DETECTION_H
#define WALL_DETECTION_H

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "irs.h"

void wall_detection_task_start(ir_sensor_t *wall_ir_sensor, ir_sensor_t *left_claw_ir, ir_sensor_t *right_claw_ir, EventGroupHandle_t event_group);
void wall_detection_task_stop(void);
void set_lower_threshold_wall(uint16_t threshold_mv);
void set_lower_threshold_left(uint16_t threshold_mv);
void set_lower_threshold_right(uint16_t threshold_mv);
void set_upper_threshold_left(const uint16_t threshold_mv);
void set_upper_threshold_right(const uint16_t threshold_mv);

#endif /* WALL_DETECTION_H */