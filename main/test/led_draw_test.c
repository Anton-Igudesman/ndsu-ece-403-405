#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "effects/led_effect_draw.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static led_cube_color_t pixels[8][8][8];
static int shows;
static int64_t now;
static int lock;
static bool fail_show;

SemaphoreHandle_t xSemaphoreCreateMutex(void) { return &lock; }
int xSemaphoreTake(SemaphoreHandle_t mutex, unsigned int timeout)
{
   (void)mutex;
   (void)timeout;
   return pdTRUE;
}
int xSemaphoreGive(SemaphoreHandle_t mutex) { (void)mutex; return pdTRUE; }
int64_t esp_timer_get_time(void) { return now; }
esp_err_t led_cube_set_voxel(size_t x, size_t y, size_t z, uint8_t r, uint8_t g, uint8_t b)
{
   assert(x < 8 && y < 8 && z < 8);
   pixels[x][y][z] = (led_cube_color_t){r, g, b};
   return ESP_OK;
}
esp_err_t led_cube_show(void) { shows++; return fail_show ? ESP_FAIL : ESP_OK; }

static void check_color(led_cube_color_t actual, led_cube_color_t expected)
{
   assert(actual.red == expected.red && actual.green == expected.green &&
      actual.blue == expected.blue);
}

int main(void)
{
   led_cube_color_t red = {255, 0, 0};
   led_cube_color_t blue = {0, 0, 255};
   led_cube_color_t orange = {255, 128, 0};
   led_cube_color_t black = {0, 0, 0};
   led_cube_color_t rendered_red = {75, 0, 0};
   led_cube_color_t rendered_blue = {0, 0, 75};
   led_cube_color_t rendered_orange = {75, 38, 0};
   led_cube_color_t slice[64];
   led_draw_status_t status;
   assert(led_effect_draw_init() == ESP_OK);
   assert(led_effect_draw_pixel(2, 3, 5, red) == ESP_OK);
   assert(led_effect_draw_pixel(1, 1, 1, orange) == ESP_OK);
   assert(led_effect_draw_slice(0, 2, slice) == ESP_OK);
   check_color(slice[2 * 8 + 3], red);
   assert(led_effect_draw_slice(1, 3, slice) == ESP_OK);
   check_color(slice[2 * 8 + 2], red);
   assert(led_effect_draw_slice(2, 5, slice) == ESP_OK);
   check_color(slice[4 * 8 + 2], red);
   assert(led_effect_draw_slice(3, 0, slice) == ESP_ERR_INVALID_ARG);
   assert(led_effect_draw_pixel(8, 0, 0, red) == ESP_ERR_INVALID_ARG);
   assert(led_effect_draw_save() == ESP_OK);
   assert(led_effect_draw_status(&status) == ESP_OK);
   assert(status.count == 1 && status.editing == 0 && !status.dirty);
   assert(led_effect_draw_play(true, 500) == ESP_ERR_INVALID_STATE);

   assert(led_effect_draw_new() == ESP_OK);
   assert(led_effect_draw_pixel(2, 3, 5, blue) == ESP_OK);
   assert(led_effect_draw_save() == ESP_OK);
   assert(led_effect_draw_load(0) == ESP_OK);
   assert(led_effect_draw_slice(1, 3, slice) == ESP_OK);
   check_color(slice[2 * 8 + 2], red);
   assert(led_effect_draw_pixel(0, 0, 0, blue) == ESP_OK);
   assert(led_effect_draw_save() == ESP_OK);
   assert(led_effect_draw_load(1) == ESP_OK);
   assert(led_effect_draw_slice(1, 0, slice) == ESP_OK);
   check_color(slice[7 * 8], black);
   assert(led_effect_draw_play(true, 49) == ESP_ERR_INVALID_ARG);
   assert(led_effect_draw_play(true, 500) == ESP_OK);
   assert(led_effect_draw_pixel(0, 0, 0, red) == ESP_ERR_INVALID_STATE);
   assert(led_effect_draw_step() == ESP_OK);
   check_color(pixels[2][3][5], rendered_red);
   check_color(pixels[1][1][1], rendered_orange);
   assert(shows == 1);
   now = 499000;
   assert(led_effect_draw_step() == ESP_OK && shows == 1);
   now = 500000;
   assert(led_effect_draw_step() == ESP_OK && shows == 2);
   check_color(pixels[2][3][5], rendered_blue);
   now = 1500000;
   assert(led_effect_draw_step() == ESP_OK && shows == 3);
   check_color(pixels[2][3][5], rendered_blue);
   assert(led_effect_draw_play(false, 500) == ESP_OK);
   fail_show = true;
   assert(led_effect_draw_step() == ESP_FAIL);
   fail_show = false;
   assert(led_effect_draw_step() == ESP_OK);
   check_color(pixels[2][3][5], rendered_blue);
   assert(led_effect_draw_delete(0) == ESP_OK);
   assert(led_effect_draw_status(&status) == ESP_OK);
   assert(status.count == 1 && status.editing == 0);
   assert(led_effect_draw_delete(0) == ESP_OK);
   assert(led_effect_draw_status(&status) == ESP_OK);
   assert(status.count == 0 && status.editing == -1 && status.dirty);

   for (int i = 0; i < DRAW_MAX_FRAMES; i++)
   {
      assert(led_effect_draw_new() == ESP_OK);
      assert(led_effect_draw_save() == ESP_OK);
   }
   assert(led_effect_draw_new() == ESP_OK);
   assert(led_effect_draw_save() == ESP_ERR_NO_MEM);
   assert(led_effect_draw_load(DRAW_MAX_FRAMES - 1) == ESP_OK);
   assert(led_effect_draw_save() == ESP_OK);
   puts("Draw tests passed");
   return 0;
}
