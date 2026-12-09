#pragma once

#include "esp_err.h"

// Register analog telemetry service with the NimBLE GATT server
esp_err_t ble_analog_telemetry_init(void);

// Notify subscribed clients of updated analog voltage measurements
esp_err_t ble_analog_telemetry_notify(void);