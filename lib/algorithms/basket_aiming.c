#include "basket_aiming.h"
#include "esp_timer.h"
#include <math.h>

#define SEARCH_SPEED 0.0f
#define SEARCH_TURN_RATE 0.5f
#define TRACK_SPEED 0.2f
#define LOCK_THRESHOLD_MV 3000
#define LOST_THRESHOLD_MV 100
#define SIGNAL_CHANGE_THRESHOLD 20.0f

static struct {
    basket_aim_state_t state;
    float last_signal_mv;
    int turn_direction;
    uint32_t last_update_ms;
    bool initialized;
} aim_state = {
    .state = BASKET_AIM_SEARCHING,
    .last_signal_mv = 0.0f,
    .turn_direction = 1,
    .last_update_ms = 0,
    .initialized = false
};

basket_aim_state_t basket_aim_at_target(
    h_bridge_handle_t *h_bridge,
    ir_sensor_t *basket_ir,
    float base_speed,
    int search_direction
) {
    if (!aim_state.initialized) {
        aim_state.last_update_ms = esp_timer_get_time() / 1000;
        aim_state.initialized = true;
    }
    
    ir_sensor_read(basket_ir);
    float sensor_mv = (float)basket_ir->curr_v_mv;
    
    switch (aim_state.state) {
        case BASKET_AIM_SEARCHING:
            if (sensor_mv > LOST_THRESHOLD_MV) {
                aim_state.state = BASKET_AIM_TRACKING;
                aim_state.last_signal_mv = sensor_mv;
                aim_state.turn_direction = search_direction;
            } else {
                float turn_rate = SEARCH_TURN_RATE * search_direction;
                set_motor_control(h_bridge, SEARCH_SPEED, turn_rate);
            }
            break;
            
        case BASKET_AIM_TRACKING: {
            if (sensor_mv < LOST_THRESHOLD_MV) {
                aim_state.state = BASKET_AIM_SEARCHING;
                break;
            } else if (sensor_mv > LOCK_THRESHOLD_MV) {
                aim_state.state = BASKET_AIM_LOCKED;
                break;
            }
            
            float signal_change = sensor_mv - aim_state.last_signal_mv;
            
            if (signal_change > SIGNAL_CHANGE_THRESHOLD) {
                float turn_rate = SEARCH_TURN_RATE * 0.3f * aim_state.turn_direction;
                set_motor_control(h_bridge, TRACK_SPEED, turn_rate);
            } else if (signal_change < -SIGNAL_CHANGE_THRESHOLD) {
                aim_state.turn_direction = -aim_state.turn_direction;
                float turn_rate = SEARCH_TURN_RATE * 0.5f * aim_state.turn_direction;
                set_motor_control(h_bridge, 0.0f, turn_rate);
            } else {
                set_motor_control(h_bridge, TRACK_SPEED, 0.0f);
            }
            
            aim_state.last_signal_mv = sensor_mv;
            break;
        }
            
        case BASKET_AIM_LOCKED:
            if (sensor_mv < LOCK_THRESHOLD_MV) {
                aim_state.state = BASKET_AIM_TRACKING;
                aim_state.last_signal_mv = sensor_mv;
            } else {
                set_motor_control(h_bridge, base_speed, 0.0f);
            }
            break;
    }
    
    return aim_state.state;
}