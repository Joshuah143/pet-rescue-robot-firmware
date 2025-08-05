#ifndef BASKET_AIMING_H
#define BASKET_AIMING_H

#include "h_bridge.h"
#include "irs.h"
#include <stdbool.h>

/* initialization function*/
esp_err_t basket_aiming_init(void);

/* basket aiming function */
esp_err_t basket_aiming(h_bridge_handle_t *d,
                            float drive_speed,
                            float turn_direction,
                            uint32_t timeout_ms,
                            float debounce_ms);

/* helper function to debug aiming */
bool beacon_is_high(void);

#endif