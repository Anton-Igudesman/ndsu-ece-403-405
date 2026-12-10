#pragma once

#include <stdint.h>
#include "esp_err.h"

esp_err_t led_effect_rubik_init(void);
esp_err_t led_effect_rubik_start(void);
esp_err_t led_effect_rubik_reset(uint8_t size);
esp_err_t led_effect_rubik_size(uint8_t *size);
esp_err_t led_effect_rubik_rotate(uint8_t axis, int layer, int direction);
esp_err_t led_effect_rubik_scramble(void);
esp_err_t led_effect_rubik_step(void);
