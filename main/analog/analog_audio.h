#pragma once

#include <stddef.h>

#include "esp_err.h"

#define ANALOG_AUDIO_NUM_BANDS 3U

// Index assignments for hardware-filtered frequency bands
typedef enum
{
   ANALOG_AUDIO_LOW = 0,
   ANALOG_AUDIO_MID,
   ANALOG_AUDIO_HIGH
} analog_audio_band_t;

// Initialize ADC hardware for analog filter inputs
esp_err_t analog_audio_init(void);

// Read and normalize analog frequency band amplitudes
esp_err_t analog_audio_read(
   float *bands_norm_out,
   size_t num_bands
);

// Read calibrated analog input voltages in millivolts
esp_err_t analog_audio_read_voltage(
   int *voltages_mv_out,
   size_t num_bands
);