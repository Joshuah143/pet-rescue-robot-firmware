#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include "esp_err.h"

#define WIFI_SSID "RollingOhms_Robot_1"
#define WIFI_PASS "robot1234"

esp_err_t wifi_init_softap(void);

#endif // WIFI_MANAGER_H