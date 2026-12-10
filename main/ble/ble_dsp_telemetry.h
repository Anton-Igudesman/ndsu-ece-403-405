#pragma once

#include "esp_err.h"

// Register DSP telemetry service with the NimBLE GATT server
esp_err_t ble_dsp_telemetry_init(void);

// Notify subscribed clients of updated DSP measurements
esp_err_t ble_dsp_telemetry_notify(void);