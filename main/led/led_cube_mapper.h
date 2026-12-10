#pragma once

#include <stddef.h>
#include "esp_err.h"

// LED cube dimension - consists of 8 identical 8x8 PCBs stacked vertically
#define LED_CUBE_SIZE 8U
#define LED_CUBE_LAYER_PIXELS 64U

// 1 = Linear test matrix, 0 = serpentine production PCB
#define LED_MATRIX_LINEAR_MAPPING 0

/*
   Logical cube coordinate system:

      X = left -> right (viewed from the front)
      Y = front -> back
      Z = bottom -> top (stacked PCB layers)

   The front face is Y = 0 and the back face is Y = 7.
   The front physical column contains LEDs 8, 9, 24, 25, 40, 41,
   56, and 57, numbered from 1.

   Each Z coordinate selects one physical 8x8 PCB layer.

   The mapper converts logical coordinates into physical
   serpentine LED indices, keeping physical wiring separate
   from effects, DSP visualization, and external control.
*/

esp_err_t led_cube_map_voxel(
   size_t x,
   size_t y,
   size_t z,
   size_t *layer_out,
   size_t *pixel_index_out
);