#include "led_cube_mapper.h"

esp_err_t led_cube_map_voxel(
   size_t x,
   size_t y,
   size_t z,
   size_t *layer_out,
   size_t *pixel_index_out
)
{
   // Validate output pointers before attempting coordinate mapping
   if (layer_out == NULL || pixel_index_out == NULL) return ESP_ERR_INVALID_ARG;

   // Coordinates must be within logical 8x8x8 cube
   if (x >= LED_CUBE_SIZE ||
      y >= LED_CUBE_SIZE ||
      z >= LED_CUBE_SIZE) return ESP_ERR_INVALID_ARG;

   // Each Z coordinate directly selects one physical PCB layer
   *layer_out = z;

      /* Logical coordinate system:
         - Origin (0, 0) is at the bottom-right corner
         - X increases from right to left
         - Y increases from bottom to top

      Physical PCB data chain:
         - D1 is at the top-left corner
         - Even physical rows progress left to right
         - Odd physical rows progress right to left
   */

   // Convert logical coordinates to physical PCB coordinates
   size_t physical_x = LED_CUBE_SIZE - 1U - x;
   size_t physical_y = LED_CUBE_SIZE - 1U - y;

   #if LED_MATRIX_LINEAR_MAPPING
      // Test matrix; every physical row progresses L -> R
      *pixel_index_out = (physical_y * LED_CUBE_SIZE) + physical_x;
   #else
      // Production PCB; alternating serpentine rows
      if ((physical_y % 2U) == 0U)
      {
         *pixel_index_out = (physical_y * LED_CUBE_SIZE) + physical_x;
      }
      else
      {
         *pixel_index_out = (physical_y * LED_CUBE_SIZE) +
            (LED_CUBE_SIZE - 1U - physical_x);
      }
   #endif

   return ESP_OK;

}