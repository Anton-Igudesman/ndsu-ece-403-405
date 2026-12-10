#pragma once

#include "esp_err.h"

// Initialize and register the system diagnostics GATT service
esp_err_t ble_system_telemetry_init(void);

// Notify subscribed clients of the active LED operating mode
esp_err_t ble_system_telemetry_notify(void);