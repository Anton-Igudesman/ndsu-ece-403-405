#pragma once

#include "esp_err.h"
#include "text/led_text.h"

#include <stdbool.h>

esp_err_t led_effect_text_init(bool start);
esp_err_t led_effect_text_step(void);

// Render text using an independently supplied configuration
esp_err_t led_effect_text_step_with_config(
   const led_text_config_t *config
);