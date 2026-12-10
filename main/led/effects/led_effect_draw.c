#include "led_effect_draw.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <string.h>

typedef struct
{
   led_cube_color_t pixels[LED_CUBE_SIZE][LED_CUBE_SIZE][LED_CUBE_SIZE];
} draw_frame_t;

static draw_frame_t s_draft;
static draw_frame_t s_frames[DRAW_MAX_FRAMES];
static draw_frame_t s_render_frame;
static SemaphoreHandle_t s_mutex;
static led_draw_status_t s_status = {.editing = -1, .interval_ms = 500};
static uint8_t s_play_index;
static int64_t s_frame_started;
static uint32_t s_revision = 1;
static uint32_t s_rendered_revision;

esp_err_t led_effect_draw_init(void)
{
   if (s_mutex != NULL) return ESP_OK;
   s_mutex = xSemaphoreCreateMutex();
   return s_mutex != NULL ? ESP_OK : ESP_ERR_NO_MEM;
}

static esp_err_t lock_draw(void)
{
   if (s_mutex == NULL) return ESP_ERR_INVALID_STATE;
   return xSemaphoreTake(s_mutex, portMAX_DELAY) == pdTRUE ? ESP_OK : ESP_FAIL;
}

esp_err_t led_effect_draw_start(void)
{
   esp_err_t result = lock_draw();
   if (result != ESP_OK) return result;
   s_frame_started = esp_timer_get_time();
   s_revision++;
   xSemaphoreGive(s_mutex);
   return ESP_OK;
}

esp_err_t led_effect_draw_status(led_draw_status_t *status)
{
   if (status == NULL) return ESP_ERR_INVALID_ARG;
   esp_err_t result = lock_draw();
   if (result != ESP_OK) return result;
   *status = s_status;
   xSemaphoreGive(s_mutex);
   return ESP_OK;
}

esp_err_t led_effect_draw_slice(uint8_t axis, uint8_t layer, led_cube_color_t pixels[64])
{
   if (axis > 2 || layer >= LED_CUBE_SIZE || pixels == NULL) return ESP_ERR_INVALID_ARG;
   esp_err_t result = lock_draw();
   if (result != ESP_OK) return result;
   for (size_t row = 0; row < 8; row++)
      for (size_t column = 0; column < 8; column++)
      {
         size_t x = axis == 0 ? layer : column;
         size_t y = axis == 0 ? column : (axis == 1 ? layer : 7 - row);
         size_t z = axis == 2 ? layer : 7 - row;
         pixels[row * 8 + column] = s_draft.pixels[x][y][z];
      }
   xSemaphoreGive(s_mutex);
   return ESP_OK;
}

esp_err_t led_effect_draw_pixel(uint8_t x, uint8_t y, uint8_t z, led_cube_color_t color)
{
   if (x >= 8 || y >= 8 || z >= 8) return ESP_ERR_INVALID_ARG;
   esp_err_t result = lock_draw();
   if (result != ESP_OK) return result;
   if (s_status.playing) result = ESP_ERR_INVALID_STATE;
   else
   {
      s_draft.pixels[x][y][z] = color;
      s_status.dirty = true;
      s_revision++;
   }
   xSemaphoreGive(s_mutex);
   return result;
}

esp_err_t led_effect_draw_new(void)
{
   esp_err_t result = lock_draw();
   if (result != ESP_OK) return result;
   if (s_status.playing) result = ESP_ERR_INVALID_STATE;
   else
   {
      memset(&s_draft, 0, sizeof(s_draft));
      s_status.editing = -1;
      s_status.dirty = false;
      s_revision++;
   }
   xSemaphoreGive(s_mutex);
   return result;
}

esp_err_t led_effect_draw_save(void)
{
   esp_err_t result = lock_draw();
   if (result != ESP_OK) return result;
   if (s_status.playing) result = ESP_ERR_INVALID_STATE;
   else if (s_status.editing < 0 && s_status.count == DRAW_MAX_FRAMES)
      result = ESP_ERR_NO_MEM;
   else
   {
      if (s_status.editing < 0) s_status.editing = s_status.count++;
      s_frames[s_status.editing] = s_draft;
      s_status.dirty = false;
   }
   xSemaphoreGive(s_mutex);
   return result;
}

esp_err_t led_effect_draw_load(uint8_t index)
{
   esp_err_t result = lock_draw();
   if (result != ESP_OK) return result;
   if (s_status.playing) result = ESP_ERR_INVALID_STATE;
   else if (index >= s_status.count) result = ESP_ERR_INVALID_ARG;
   else
   {
      s_draft = s_frames[index];
      s_status.editing = index;
      s_status.dirty = false;
      s_revision++;
   }
   xSemaphoreGive(s_mutex);
   return result;
}

esp_err_t led_effect_draw_delete(uint8_t index)
{
   esp_err_t result = lock_draw();
   if (result != ESP_OK) return result;
   if (s_status.playing) result = ESP_ERR_INVALID_STATE;
   else if (index >= s_status.count) result = ESP_ERR_INVALID_ARG;
   else
   {
      for (size_t i = index; i + 1U < s_status.count; i++)
         s_frames[i] = s_frames[i + 1U];
      s_status.count--;
      if (s_status.editing == index)
      {
         s_status.editing = -1;
         s_status.dirty = true;
      }
      else if (s_status.editing > index) s_status.editing--;
   }
   xSemaphoreGive(s_mutex);
   return result;
}

esp_err_t led_effect_draw_play(bool playing, uint32_t interval_ms)
{
   if (interval_ms < DRAW_MIN_INTERVAL_MS || interval_ms > DRAW_MAX_INTERVAL_MS)
      return ESP_ERR_INVALID_ARG;
   esp_err_t result = lock_draw();
   if (result != ESP_OK) return result;
   if (playing && s_status.count < 2) result = ESP_ERR_INVALID_STATE;
   else
   {
      if (playing && !s_status.playing) s_play_index = 0;
      s_status.playing = playing;
      s_status.interval_ms = interval_ms;
      s_frame_started = esp_timer_get_time();
      s_revision++;
   }
   xSemaphoreGive(s_mutex);
   return result;
}

esp_err_t led_effect_draw_step(void)
{
   esp_err_t result = lock_draw();
   if (result != ESP_OK) return result;
   if (s_status.playing)
   {
      int64_t now = esp_timer_get_time();
      int64_t interval = (int64_t)s_status.interval_ms * 1000;
      if (now - s_frame_started >= interval)
      {
         int64_t steps = (now - s_frame_started) / interval;
         s_play_index = (uint8_t)((s_play_index + steps) % s_status.count);
         s_frame_started += steps * interval;
         s_revision++;
      }
   }
   if (s_rendered_revision == s_revision)
   {
      xSemaphoreGive(s_mutex);
      return ESP_OK;
   }
   s_render_frame = s_status.playing ? s_frames[s_play_index] : s_draft;
   uint32_t revision = s_revision;
   xSemaphoreGive(s_mutex);

   for (size_t x = 0; x < 8; x++)
      for (size_t y = 0; y < 8; y++)
         for (size_t z = 0; z < 8; z++)
         {
            led_cube_color_t color = s_render_frame.pixels[x][y][z];
            result = led_cube_set_voxel(x, y, z,
               (uint8_t)(((uint32_t)color.red * LED_CUBE_MAX_BRIGHTNESS + 127U) / 255U),
               (uint8_t)(((uint32_t)color.green * LED_CUBE_MAX_BRIGHTNESS + 127U) / 255U),
               (uint8_t)(((uint32_t)color.blue * LED_CUBE_MAX_BRIGHTNESS + 127U) / 255U));
            if (result != ESP_OK) return result;
         }
   result = led_cube_show();
   if (result != ESP_OK) return result;
   result = lock_draw();
   if (result != ESP_OK) return result;
   s_rendered_revision = revision;
   xSemaphoreGive(s_mutex);
   return ESP_OK;
}
