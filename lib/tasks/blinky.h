//
// Created by Joshua Himmens on 2025-06-12.
//

#ifndef BLINKY_H
#define BLINKY_H

#include "driver/gpio.h"
#include <stdint.h>

void init_blinky_task(gpio_num_t pin_number);

#endif // BLINKY_H
