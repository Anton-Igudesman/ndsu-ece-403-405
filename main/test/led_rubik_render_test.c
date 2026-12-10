#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "led_cube.h"
#include "effects/led_effect_rubik.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static led_cube_color_t pixels[8][64];
static int shows;
static bool fail_show;

SemaphoreHandle_t xSemaphoreCreateMutex(void) { return pixels; }
int xSemaphoreTake(SemaphoreHandle_t mutex, unsigned int timeout)
{
   (void)mutex;
   (void)timeout;
   return pdTRUE;
}
int xSemaphoreGive(SemaphoreHandle_t mutex) { (void)mutex; return pdTRUE; }
uint32_t random_uint32_range(uint32_t min, uint32_t max) { (void)max; return min; }
esp_err_t led_cube_clear(void) { memset(pixels, 0, sizeof(pixels)); return ESP_OK; }
esp_err_t led_cube_set_voxel(size_t x, size_t y, size_t z, uint8_t r, uint8_t g, uint8_t b)
{
   size_t layer, index;
   esp_err_t status = led_cube_map_voxel(x, y, z, &layer, &index);
   if (status != ESP_OK) return status;
   pixels[layer][index] = (led_cube_color_t){r, g, b};
   return ESP_OK;
}
esp_err_t led_cube_show(void)
{
   shows++;
   return fail_show ? ESP_FAIL : ESP_OK;
}

int main(void)
{
   static const size_t front[] = {7, 8, 23, 24, 39, 40, 55, 56};
   bool seen[64] = {false};
   for (size_t x = 0; x < 8; x++)
   {
      size_t layer, index;
      assert(led_cube_map_voxel(x, 0, 3, &layer, &index) == ESP_OK);
      assert(layer == 3 && index == front[7 - x]);
      seen[index] = true;
   }
   for (size_t y = 0; y < 8; y++)
      for (size_t x = 0; x < 8; x++)
      {
         size_t layer, index;
         assert(led_cube_map_voxel(x, y, 0, &layer, &index) == ESP_OK);
         if (y != 0) { assert(!seen[index]); seen[index] = true; }
      }

   assert(led_effect_rubik_init() == ESP_OK);
   assert(led_effect_rubik_step() == ESP_OK);
   assert(shows == 1);
   for (size_t z = 0; z < 8; z++)
      for (size_t y = 0; y < 8; y++)
         for (size_t x = 0; x < 8; x++)
         {
            size_t layer, index;
            assert(led_cube_map_voxel(x, y, z, &layer, &index) == ESP_OK);
            led_cube_color_t c = pixels[layer][index];
            int boundaries = (x == 0 || x == 7) + (y == 0 || y == 7) +
               (z == 0 || z == 7);
            if (boundaries != 1) assert(c.red == 0 && c.green == 0 && c.blue == 0);
            else if (z == 0) assert(c.red == 75 && c.green == 75 && c.blue == 0);
            else if (z == 7) assert(c.red == 75 && c.green == 75 && c.blue == 75);
            else if (y == 0) assert(c.red == 0 && c.green == 75 && c.blue == 0);
            else if (y == 7) assert(c.red == 0 && c.green == 0 && c.blue == 75);
            else if (x == 0) assert(c.red == 75 && c.green == 25 && c.blue == 0);
            else assert(c.red == 75 && c.green == 0 && c.blue == 0);
         }
   assert(led_effect_rubik_step() == ESP_OK && shows == 1);
   assert(led_effect_rubik_rotate(1, -1, 1) == ESP_OK);
   fail_show = true;
   assert(led_effect_rubik_step() == ESP_FAIL && shows == 2);
   fail_show = false;
   assert(led_effect_rubik_step() == ESP_OK && shows == 3);
   assert(led_effect_rubik_step() == ESP_OK && shows == 3);
   assert(led_effect_rubik_start() == ESP_OK);
   assert(led_effect_rubik_step() == ESP_OK && shows == 4);
   puts("Rubik rendering and mapping tests passed");
   return 0;
}
