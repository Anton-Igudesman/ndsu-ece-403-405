#ifndef BLE_TELEMETRY_H
#define BLE_TELEMETRY_H

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "dsp/spectrum_map.h"

// Makes up data for BLE advertising packet 
typedef struct
{
   uint8_t frame_id; // Wraps at 255 
   uint16_t peak_bin;
   uint16_t peak_hz_q; // Quantized (integer) Hz
   uint8_t band_level_q[SPECTRUM_NUM_BANDS]; // 0 -> 255 quantized normalized bands
} ble_telemetry_snapshot_t;

esp_err_t ble_telemetry_init(void);
esp_err_t ble_telemetry_start(void);

esp_err_t ble_telemetry_update_snapshot(
   uint16_t peak_bin,
   float peak_hz,
   const float *bands_norm,
   size_t num_bands
);

esp_err_t ble_telemetry_get_snapshot(
   ble_telemetry_snapshot_t *snapshot_out
);

// Invalidate telemetry when digital audio processing stops
void ble_telemetry_invalidate_snapshot(void);

#endif