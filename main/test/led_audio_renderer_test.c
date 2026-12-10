#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "led_cube_renderer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static led_cube_color_t pixels[8][8][8];
static int shows;
static int mutexes[2];
static unsigned mutex_count;

SemaphoreHandle_t xSemaphoreCreateMutex(void)
{
   assert(mutex_count < 2);
   return &mutexes[mutex_count++];
}
int xSemaphoreTake(SemaphoreHandle_t mutex, unsigned int timeout)
{
   (void)mutex;
   (void)timeout;
   return pdTRUE;
}
int xSemaphoreGive(SemaphoreHandle_t mutex) { (void)mutex; return pdTRUE; }
esp_err_t led_cube_clear(void) { memset(pixels, 0, sizeof(pixels)); return ESP_OK; }
esp_err_t led_cube_set_voxel(size_t x, size_t y, size_t z, uint8_t r, uint8_t g, uint8_t b)
{
   assert(x < 8 && y < 8 && z < 8);
   pixels[x][y][z] = (led_cube_color_t){r, g, b};
   return ESP_OK;
}
esp_err_t led_cube_show(void) { shows++; return ESP_OK; }

static void check_eq(const float *bands)
{
   assert(led_cube_render_eq(bands) == ESP_OK);
   for (size_t x = 0; x < 8; x++)
      for (size_t y = 0; y < 8; y++)
         for (size_t z = 0; z < 8; z++)
         {
            led_cube_color_t c = pixels[x][y][z];
            if (z >= eq_band_to_height(bands[x]))
               assert(c.red == 0 && c.green == 0 && c.blue == 0);
            else if (z < 3)
               assert(c.red == 0 && c.green == 255 && c.blue == 0);
            else if (z < 6)
               assert(c.red == 255 && c.green == 255 && c.blue == 0);
            else
               assert(c.red == 255 && c.green == 0 && c.blue == 0);
         }
}

int main(void)
{
   assert(led_cube_renderer_eq_init() == ESP_OK);
   assert(led_cube_renderer_analog_init() == ESP_OK);
   led_cube_eq_config_t analog_config;
   assert(led_cube_renderer_get_analog_config(&analog_config) == ESP_OK);
   assert(analog_config.low_levels == 4 && analog_config.mid_levels == 0 &&
      analog_config.high_levels == 4);
   const float default_bands[] = {0.25f, 1.0f, 0.75f};
   assert(led_cube_render_analog_pulse(default_bands) == ESP_OK);
   for (size_t z = 0; z < 8; z++)
   {
      led_cube_color_t c = pixels[0][0][z];
      if (z < 4) assert(c.red == 0 && c.green == 19 && c.blue == 0);
      else assert(c.red == 56 && c.green == 0 && c.blue == 0);
   }
   analog_config.low_levels = 3;
   analog_config.mid_levels = 3;
   analog_config.high_levels = 2;
   assert(led_cube_renderer_set_analog_config(&analog_config) == ESP_OK);
   const float low[] = {1, 0, 0, 0, 0, 0, 0, 0};
   const float high[] = {0, 0, 0, 0, 0, 0, 0, 1};
   const float gradient[] = {0, 0.125f, 0.25f, 0.375f, 0.5f, 0.625f, 0.75f, 1};
   check_eq(low);
   check_eq(high);
   check_eq(gradient);
   const float mid_inputs[] = {0.0f, 0.025f, 0.125f, 0.5f};
   const uint8_t expected_mid[] = {0, 2, 9, 38};
   for (size_t step = 0; step < 4; step++)
   {
      float bands[] = {0.25f, mid_inputs[step], 0.75f};
      assert(led_cube_render_analog_pulse(bands) == ESP_OK);
      for (size_t x = 0; x < 8; x++)
         for (size_t y = 0; y < 8; y++)
            for (size_t z = 0; z < 8; z++)
            {
               led_cube_color_t c = pixels[x][y][z];
               if (z < 3) assert(c.red == 0 && c.green == 19 && c.blue == 0);
               else if (z < 6)
               {
                  assert(c.red == expected_mid[step] &&
                     c.green == expected_mid[step] && c.blue == 0);
               }
               else assert(c.red == 56 && c.green == 0 && c.blue == 0);
            }
   }
   assert(shows == 8);
   puts("Audio renderer tests passed");
   return 0;
}
