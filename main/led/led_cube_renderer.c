#include "led_cube_renderer.h"
#include "led_cube.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// Default cube configuration
static led_cube_eq_config_t s_eq_config = 
{
   .low_levels = 3,
   .mid_levels = 3,
   .high_levels = 2,

   .low_color = {0, 255, 0},
   .mid_color = {255, 255, 0},
   .high_color = {255, 0, 0}
};

// Protect shared EQ configuration
static SemaphoreHandle_t s_eq_mutex = NULL;

// Analog Pulse configuration
static led_cube_eq_config_t s_analog_config =
{
   .low_levels = 4,
   .mid_levels = 0,
   .high_levels = 4,

   .low_color = {0, 255, 0},
   .mid_color = {255, 255, 0},
   .high_color = {255, 0, 0}
};

// Protect shared Analog Pulse configuration
static SemaphoreHandle_t s_analog_mutex = NULL;

// Validate layer allocations for digital and analog audio effects
static esp_err_t validate_audio_config(
   const led_cube_eq_config_t *config
)
{
   if (config == NULL) return ESP_ERR_INVALID_ARG;

   if (config->low_levels > LED_CUBE_SIZE ||
      config->mid_levels > LED_CUBE_SIZE ||
      config->high_levels > LED_CUBE_SIZE) return ESP_ERR_INVALID_ARG;

   size_t total_levels =
      config->low_levels +
      config->mid_levels +
      config->high_levels;

   if (total_levels != LED_CUBE_SIZE) return ESP_ERR_INVALID_ARG;

   return ESP_OK;
}

// Initialize synchronization for shared EQ configuration
esp_err_t led_cube_renderer_eq_init(void)
{
   if (s_eq_mutex == NULL)
   {
      s_eq_mutex = xSemaphoreCreateMutex();
      if (s_eq_mutex == NULL) return ESP_ERR_NO_MEM;
   }

   return ESP_OK;
}

// Set equalizer behavior (frequency band levels and associated colors)
esp_err_t led_cube_renderer_set_eq_config(
   const led_cube_eq_config_t *config
)
{
   // Validate requested layer allocations
   esp_err_t status = validate_audio_config(config);
   if (status != ESP_OK) return status;

   // Protect shared configuration during update
   if (s_eq_mutex == NULL) return ESP_ERR_INVALID_STATE;
   if (xSemaphoreTake(s_eq_mutex, portMAX_DELAY) != pdTRUE) return ESP_FAIL;

   s_eq_config = *config;

   xSemaphoreGive(s_eq_mutex);

   return ESP_OK;
}

// Retrieve the current EQ zone sizes and colors
esp_err_t led_cube_renderer_get_eq_config(
   led_cube_eq_config_t *config
)
{
   if (config == NULL) return ESP_ERR_INVALID_ARG;

   // Protect shared configuration during retrieval
   if (s_eq_mutex == NULL) return ESP_ERR_INVALID_STATE;
   if (xSemaphoreTake(s_eq_mutex, portMAX_DELAY) != pdTRUE) return ESP_FAIL;

   *config = s_eq_config;

   xSemaphoreGive(s_eq_mutex);

   return ESP_OK;
}

// Initialize synchronization for Analog Pulse configuration
esp_err_t led_cube_renderer_analog_init(void)
{
   if (s_analog_mutex == NULL)
   {
      s_analog_mutex = xSemaphoreCreateMutex();
      if (s_analog_mutex == NULL) return ESP_ERR_NO_MEM;
   }

   return ESP_OK;
}

// Update Analog Pulse layer allocations and colors
esp_err_t led_cube_renderer_set_analog_config(
   const led_cube_eq_config_t *config
)
{
   esp_err_t status = validate_audio_config(config);
   if (status != ESP_OK) return status;

   if (s_analog_mutex == NULL) return ESP_ERR_INVALID_STATE;
   if (xSemaphoreTake(s_analog_mutex, portMAX_DELAY) != pdTRUE) return ESP_FAIL;

   s_analog_config = *config;

   xSemaphoreGive(s_analog_mutex);

   return ESP_OK;
}

// Retrieve current Analog Pulse configuration
esp_err_t led_cube_renderer_get_analog_config(
   led_cube_eq_config_t *config
)
{
   if (config == NULL) return ESP_ERR_INVALID_ARG;

   if (s_analog_mutex == NULL) return ESP_ERR_INVALID_STATE;
   if (xSemaphoreTake(s_analog_mutex, portMAX_DELAY) != pdTRUE) return ESP_FAIL;

   *config = s_analog_config;

   xSemaphoreGive(s_analog_mutex);

   return ESP_OK;
}

// Takes a z level (PCB layer) and returns configured color for that level
static led_cube_color_t eq_color_for_level(size_t z, const led_cube_eq_config_t *config)
{
   if (z < config->low_levels) return config->low_color;
   if (z < (config->low_levels + config->mid_levels)) return config->mid_color;
   return config->high_color;
}

// Convert normalized band magnitude into EQ column height
size_t eq_band_to_height(float normalized_band_level)
{
   // Clamp normalized DSP output to the valid range
   if (normalized_band_level <= 0.0f) return 0U;
   if (normalized_band_level >= 1.0f) return LED_CUBE_SIZE;

   return (size_t)(
      normalized_band_level * (float)LED_CUBE_SIZE + 0.5f
   );
}

esp_err_t led_cube_render_eq(const float *bands_norm)
{
   if (bands_norm == NULL) return ESP_ERR_INVALID_ARG;

   // Retrieve thread-safe snapshot of EQ configuration
   led_cube_eq_config_t config;
   esp_err_t status = led_cube_renderer_get_eq_config(&config);
   if (status != ESP_OK) return status;

   status = led_cube_clear();
   if (status != ESP_OK) return status;

   for (size_t x = 0; x < LED_CUBE_SIZE; x++)
   {
      size_t height = eq_band_to_height(bands_norm[x]);

      for (size_t z = 0; z < height; z++)
      {
         led_cube_color_t color = eq_color_for_level(z, &config);

         // Repeat each X/Z EQ position across the full Y depth
         for (size_t y = 0; y < LED_CUBE_SIZE; y++)
         {
            status = led_cube_set_voxel(
               x,
               y,
               z,
               color.red,
               color.green,
               color.blue
            );

            if (status != ESP_OK) return status;
         }
      }
   }

   return led_cube_show();
}

// Scale configured RGB color according to normalized analog amplitude
static led_cube_color_t analog_scale_color(
   led_cube_color_t color,
   float amplitude
)
{
   if (amplitude < 0.0f) amplitude = 0.0f;
   if (amplitude > 1.0f) amplitude = 1.0f;

   float scale = amplitude * (float)LED_CUBE_MAX_BRIGHTNESS / 255.0f;

   return (led_cube_color_t)
   {
      .red = (uint8_t)(color.red * scale + 0.5f),
      .green = (uint8_t)(color.green * scale + 0.5f),
      .blue = (uint8_t)(color.blue * scale + 0.5f)
   };
}

// Render a group of physical layers using the supplied RGB color
static esp_err_t analog_render_layers(
   size_t start_layer,
   size_t layer_count,
   led_cube_color_t color
)
{
   if (start_layer > LED_CUBE_SIZE ||
      layer_count > LED_CUBE_SIZE - start_layer)
      return ESP_ERR_INVALID_ARG;

   for (size_t z = start_layer; z < start_layer + layer_count; z++)
   {
      for (size_t y = 0; y < LED_CUBE_SIZE; y++)
      {
         for (size_t x = 0; x < LED_CUBE_SIZE; x++)
         {
            esp_err_t status = led_cube_set_voxel(
               x,
               y,
               z,
               color.red,
               color.green,
               color.blue
            );

            if (status != ESP_OK) return status;
         }
      }
   }

   return ESP_OK;
}

// Render each frequency band's amplitude across its assigned layers
esp_err_t led_cube_render_analog_pulse(const float *bands_norm)
{
   if (bands_norm == NULL) return ESP_ERR_INVALID_ARG;

   // Retrieve a thread-safe configuration snapshot
   led_cube_eq_config_t config;
   esp_err_t status = led_cube_renderer_get_analog_config(&config);
   if (status != ESP_OK) return status;

   // Calculate layer allocations and amplitude-scaled colors
   const size_t layer_counts[] =
   {
      config.low_levels,
      config.mid_levels,
      config.high_levels
   };

   const led_cube_color_t colors[] =
   {
      analog_scale_color(config.low_color, bands_norm[0]),
      analog_scale_color(config.mid_color, bands_norm[1]),
      analog_scale_color(config.high_color, bands_norm[2])
   };

   // Render each frequency band's assigned layers
   size_t start_layer = 0;

   for (size_t i = 0; i < 3U; i++)
   {
      status = analog_render_layers(
         start_layer,
         layer_counts[i],
         colors[i]
      );

      if (status != ESP_OK) return status;

      start_layer += layer_counts[i];
   }

   // Transmit the completed framebuffer once
   return led_cube_show();
}