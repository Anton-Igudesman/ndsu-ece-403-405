#include "led_effect_rubik.h"
#include "rubik_cube.h"
#include "led_cube.h"
#include "random_utils.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static rubik_cube_t s_cube;
static SemaphoreHandle_t s_mutex;
static uint32_t s_revision;
static uint32_t s_rendered_revision;

esp_err_t led_effect_rubik_init(void)
{
   s_mutex = xSemaphoreCreateMutex();
   if (s_mutex == NULL) return ESP_ERR_NO_MEM;
   if (!rubik_cube_reset(&s_cube, 3)) return ESP_FAIL;
   s_revision = 1;
   s_rendered_revision = 0;
   return ESP_OK;
}

esp_err_t led_effect_rubik_start(void)
{
   if (s_mutex == NULL) return ESP_ERR_INVALID_STATE;
   if (xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE) return ESP_FAIL;
   s_revision++;
   xSemaphoreGive(s_mutex);
   return ESP_OK;
}

esp_err_t led_effect_rubik_reset(uint8_t size)
{
   if (size < 2 || size > 6) return ESP_ERR_INVALID_ARG;
   if (s_mutex == NULL) return ESP_ERR_INVALID_STATE;
   if (xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE) return ESP_FAIL;
   bool ok = rubik_cube_reset(&s_cube, size);
   if (ok) s_revision++;
   xSemaphoreGive(s_mutex);
   return ok ? ESP_OK : ESP_FAIL;
}

esp_err_t led_effect_rubik_size(uint8_t *size)
{
   if (size == NULL) return ESP_ERR_INVALID_ARG;
   if (s_mutex == NULL) return ESP_ERR_INVALID_STATE;
   if (xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE) return ESP_FAIL;
   *size = s_cube.size;
   xSemaphoreGive(s_mutex);
   return ESP_OK;
}

esp_err_t led_effect_rubik_rotate(uint8_t axis, int layer, int direction)
{
   if (s_mutex == NULL) return ESP_ERR_INVALID_STATE;
   if (xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE) return ESP_FAIL;
   bool ok = rubik_cube_rotate(&s_cube, axis, layer, direction);
   if (ok) s_revision++;
   xSemaphoreGive(s_mutex);
   return ok ? ESP_OK : ESP_ERR_INVALID_ARG;
}

esp_err_t led_effect_rubik_scramble(void)
{
   if (s_mutex == NULL) return ESP_ERR_INVALID_STATE;
   if (xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE) return ESP_FAIL;
   for (int i = 0; i < 40; i++)
   {
      uint8_t axis = (uint8_t)random_uint32_range(0, 2);
      int layer = (int)random_uint32_range(0, s_cube.size - 1);
      int direction = random_uint32_range(0, 1) ? 1 : -1;
      if (!rubik_cube_rotate(&s_cube, axis, layer, direction))
      {
         xSemaphoreGive(s_mutex);
         return ESP_FAIL;
      }
   }
   s_revision++;
   xSemaphoreGive(s_mutex);
   return ESP_OK;
}

esp_err_t led_effect_rubik_step(void)
{
   static const led_cube_color_t colors[6] = {
      {75, 25, 0}, {75, 0, 0}, {0, 75, 0},
      {0, 0, 75}, {75, 75, 0}, {75, 75, 75}
   };
   if (s_mutex == NULL) return ESP_ERR_INVALID_STATE;
   if (xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE) return ESP_FAIL;
   if (s_rendered_revision == s_revision)
   {
      xSemaphoreGive(s_mutex);
      return ESP_OK;
   }
   rubik_cube_t cube = s_cube;
   uint32_t revision = s_revision;
   xSemaphoreGive(s_mutex);

   esp_err_t status = led_cube_clear();
   if (status != ESP_OK) return status;
   for (int face = 0; face < 6; face++)
   {
      int axis = face / 2;
      int u_axis = (axis + 1) % 3;
      int v_axis = (axis + 2) % 3;
      for (int u = 0; u < 6; u++)
      {
         for (int v = 0; v < 6; v++)
         {
            int p[3] = {0, 0, 0};
            p[axis] = (face % 2) ? 7 : 0;
            p[u_axis] = u + 1;
            p[v_axis] = v + 1;
            uint8_t piece_u = rubik_cube_pixel_piece(cube.size, (uint8_t)u);
            uint8_t piece_v = rubik_cube_pixel_piece(cube.size, (uint8_t)v);
            led_cube_color_t color = colors[cube.stickers[face][piece_u][piece_v]];
            status = led_cube_set_voxel(p[0], p[1], p[2], color.red, color.green, color.blue);
            if (status != ESP_OK) return status;
         }
      }
   }
   status = led_cube_show();
   if (status != ESP_OK) return status;
   if (xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE) return ESP_FAIL;
   s_rendered_revision = revision;
   xSemaphoreGive(s_mutex);
   return ESP_OK;
}
