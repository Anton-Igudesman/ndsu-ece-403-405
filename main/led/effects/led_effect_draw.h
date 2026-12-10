#pragma once

#include "esp_err.h"
#include "led_cube.h"
#include <stdbool.h>
#include <stdint.h>

#define DRAW_MAX_FRAMES 16
#define DRAW_MIN_INTERVAL_MS 50
#define DRAW_MAX_INTERVAL_MS 10000

typedef struct
{
   uint8_t count;
   int editing;
   bool playing;
   bool dirty;
   uint32_t interval_ms;
} led_draw_status_t;

esp_err_t led_effect_draw_init(void);
esp_err_t led_effect_draw_start(void);
esp_err_t led_effect_draw_step(void);
esp_err_t led_effect_draw_status(led_draw_status_t *status);
esp_err_t led_effect_draw_slice(uint8_t axis, uint8_t layer, led_cube_color_t pixels[64]);
esp_err_t led_effect_draw_pixel(uint8_t x, uint8_t y, uint8_t z, led_cube_color_t color);
esp_err_t led_effect_draw_new(void);
esp_err_t led_effect_draw_save(void);
esp_err_t led_effect_draw_load(uint8_t index);
esp_err_t led_effect_draw_delete(uint8_t index);
esp_err_t led_effect_draw_play(bool playing, uint32_t interval_ms);
