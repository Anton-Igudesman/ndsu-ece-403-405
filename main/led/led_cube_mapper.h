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

      X = right -> left
      Y = bottom -> top (PCB top view)
      Z = bottom -> top (stacked PCB layers)

   PCB top view:
      - Origin (0, 0) is at the bottom-right corner
      - Front face (opposite DIN): X = 0
      - Back face (DIN side): X = 7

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