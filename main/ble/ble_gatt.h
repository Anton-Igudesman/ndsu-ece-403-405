#pragma once

#include "esp_err.h"

// Register custom GATT services and characteristics with NimBLE
esp_err_t ble_gatt_init(void);