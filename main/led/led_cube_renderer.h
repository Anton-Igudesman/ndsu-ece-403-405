#pragma once

#include <stddef.h>
#include<stdint.h>

#include "esp_err.h"
#include "led_cube.h"

/*
   Render an 8-band audio spectrum into the 8x8x8 LED cube.

   EQ mapping:
      X = frequency band (0 = low on the left, 7 = high on the right)
      Y = front-to-back depth
      Z = amplitude / height

   Each active X/Z position is repeated across the full Y depth.

   Default EQ colors are assigned by Z height:
      lower levels  = green
      middle levels = yellow
      upper levels  = red
*/

typedef struct
{
   size_t low_levels;
   size_t mid_levels;
   size_t high_levels;

   led_cube_color_t low_color;
   led_cube_color_t mid_color;
   led_cube_color_t high_color;
} led_cube_eq_config_t;

// Initialize synchronization for shared EQ configuration
esp_err_t led_cube_renderer_eq_init(void);

/*
   Configure EQ zone sizes and colors.

   The total number of configured levels must equal LED_CUBE_SIZE.
*/
esp_err_t led_cube_renderer_set_eq_config(
   const led_cube_eq_config_t *config
);

// Retrieve the current EQ zone sizes and colors
esp_err_t led_cube_renderer_get_eq_config(
   led_cube_eq_config_t *config
);

// Convert normalized band magnitude into EQ column height
size_t eq_band_to_height(float normalized_band_level);

/*
   Render normalized 8-band spectrum data into the cube.

   X = frequency band, low to high from left to right
   Y = full cube depth
   Z = amplitude / height
*/
esp_err_t led_cube_render_eq(
   const float *bands_norm
);

// Initialize independent Analog Pulse configuration
esp_err_t led_cube_renderer_analog_init(void);
esp_err_t led_cube_renderer_set_analog_config(const led_cube_eq_config_t *config);
esp_err_t led_cube_renderer_get_analog_config(led_cube_eq_config_t *config);

// Render three normalized analog frequency band amplitudes
esp_err_t led_cube_render_analog_pulse(const float *bands_norm);