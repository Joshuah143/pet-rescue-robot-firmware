#ifndef BASKET_AIMING_H
#define BASKET_AIMING_H

#include "h_bridge.h"
#include "irs.h"
#include <stdbool.h>

typedef enum {
    BASKET_AIM_SEARCHING,
    BASKET_AIM_TRACKING,
    BASKET_AIM_LOCKED
} basket_aim_state_t;

basket_aim_state_t basket_aim_at_target(
    h_bridge_handle_t *h_bridge,
    ir_sensor_t *basket_ir,
    float base_speed,
    int search_direction
);

#endif