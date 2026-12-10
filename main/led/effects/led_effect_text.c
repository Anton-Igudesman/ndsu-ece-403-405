#include "led_effect_text.h"
#include "led_cube.h"
#include "text/led_font3x5.h"
#include "text/led_text.h"

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

#include "esp_timer.h"

/*
   The cube has four vertical faces, each 8 columns wide.
   The four corner columns are shared between adjacent faces,
   so each corner is counted only once.

   (4 * 8) - 4 = 28 unique perimeter columns.
*/
#define LED_TEXT_DISPLAY_WIDTH 28

// 1 = sing 8x8 matrix, 0 = full cube perimeter
#define LED_TEXT_TEST_MODE 0
#define LED_TEXT_TEST_WIDTH 8

// Add one blank bolumn between adjacent characters
#define LED_TEXT_CHARACTER_SPACING 1
#define LED_TEXT_CHARACTER_ADVANCE (LED_FONT_3x5_WIDTH + LED_TEXT_CHARACTER_SPACING)

// Runtime state for scrolling text effect
static int32_t s_scroll_offset = 0;
static int64_t s_last_scroll_time_us = 0;

static uint32_t s_weave_phase = 0;
static int64_t s_last_weave_time_us = 0;

// Runtime state for moving face depth
static int32_t s_current_depth = 0;
static int32_t s_depth_direction = 1;
static int64_t s_last_depth_time_us = 0;

// Track animation style changes while text mode is active
static led_text_style_t s_last_style = LED_TEXT_STYLE_STANDARD;

// Reset animation state and optionally start the timing clock
esp_err_t led_effect_text_init(bool start)
{
   s_scroll_offset = 0;
   s_weave_phase = 0;
   s_current_depth = 0;
   s_depth_direction = 1;
   s_last_style = LED_TEXT_STYLE_STANDARD;

   // If start parameter is passed we get current time
   int64_t now = start ? esp_timer_get_time() : 0;

   s_last_scroll_time_us = now;
   s_last_weave_time_us = now;
   s_last_depth_time_us = now;

   return ESP_OK;
}

// Determine horizontal display width for the selected animation
static int32_t led_text_get_display_width(led_text_style_t style)
{
   // Single matrix testing is limited to eight columns
   if (LED_TEXT_TEST_MODE) return LED_TEXT_TEST_WIDTH;

   if (style == LED_TEXT_STYLE_MOVING_FACE) return LED_CUBE_SIZE;

   return LED_TEXT_DISPLAY_WIDTH;
}

// Calculate vertical offset for individual character
static int32_t led_text_get_weave_offset(
   size_t index,
   const led_text_weave_config_t *config
)
{
   // Custom patterns use explicit offsets instead of amplitude and wavelength
   if (config->pattern == LED_TEXT_WEAVE_CUSTOM)
   {
      size_t position = (index + s_weave_phase) % config->custom_pattern_length;
      return config->custom_pattern[position];
   }

   // Calculate normalized position within repeating pattern (0 to 1)
   float phase = (float)((index + s_weave_phase) % config->wavelength)
      / config->wavelength;

   float amplitude = (float)config->amplitude;

   switch (config->pattern)
   {
      // Smooth sinusoidal movement
      case LED_TEXT_WEAVE_SINE:
         return (int32_t)roundf(amplitude * sinf(phase * 6.2831853f));

      // Linear rise and fall between vertical extremes
      case LED_TEXT_WEAVE_ZIGZAG:
         return (int32_t)roundf(amplitude * (1.0f - 4.0f * fabsf(phase - 0.5f)));

      // Alternate between upper and lower positions
      case LED_TEXT_WEAVE_ALTERNATING:
         return phase < 0.5f
            ? (int32_t)amplitude
            : -(int32_t)amplitude;

      // Gradually rise before returning to lowest position
      case LED_TEXT_WEAVE_STAIRCASE:
         return (int32_t)roundf(amplitude * (2.0f * phase - 1.0f));

      default:
         return 0;
   }
}

// Update the current depth independently of horizontal scrolling
static bool led_text_update_depth(
   const led_text_depth_config_t *config,
   int64_t now
)
{
   int32_t previous_depth = s_current_depth;

   // Fixed mode holds the text at the configured depth
   if (config->mode == LED_TEXT_DEPTH_FIXED)
   {
      s_current_depth = config->fixed_depth;

      // Re-render only necessary if these are different values
      return s_current_depth != previous_depth;
   }

   // Correct current depth if movement boundaries have changed
   if (s_current_depth < config->min_depth)
   {
      s_current_depth = config->min_depth;
      s_depth_direction = 1;
   }
   else if (s_current_depth > config->max_depth)
   {
      s_current_depth = config->max_depth;
      s_depth_direction = -1;
   }

   // Wait until configured depth movement interval has elapsed
   if (now - s_last_depth_time_us < (int64_t)config->interval_ms * 1000)
      return s_current_depth != previous_depth;

   s_last_depth_time_us = now;

   // Reverse direction when either depth boundary is reached
   if (s_current_depth >= config->max_depth) s_depth_direction = -1;
   else if (s_current_depth <= config->min_depth) s_depth_direction = 1;

   s_current_depth += s_depth_direction;

   return s_current_depth != previous_depth;
}

// Map a text pixel to its physical cube coordinates
static esp_err_t led_text_map_pixel(
   size_t column,
   int32_t row,
   led_text_style_t style,
   size_t *x,
   size_t *y,
   size_t *z
)
{
   if (!x || !y || !z) return ESP_ERR_INVALID_ARG; 
   if (row < 0 || row >= LED_CUBE_SIZE ||
      column >= (size_t)led_text_get_display_width(style)) return ESP_ERR_INVALID_ARG;

#if LED_TEXT_TEST_MODE
// Single matrix: X/Y plane on layer 0
   *x = column;
   *y = (size_t)row;
   *z = 0;
#else
   // Moving face: Y/Z plane at the current X depth
   if (style == LED_TEXT_STYLE_MOVING_FACE)
   {
      *x = (size_t)s_current_depth;
      *y = LED_CUBE_SIZE - 1U - column;
      *z = LED_CUBE_SIZE - 1U - (size_t)row;

      return ESP_OK;
   }

   // Left face: columns 0-7
   // X increases from 0 -> 7; Y stays at 0
   if (column < 8)
   {
      *x = column;
      *y = 0;
   }

   // Back face (DIN side): columns 8-14
   // X stays at 7; Y increases from 1 -> 7
   else if (column < 15)
   {
      *x = 7;
      *y = column - 7;
   }

   // Right face: columns 15-21
   // X decreases from 6 -> 0; Y stays at 7
   else if (column < 22)
   {
      *x = 21 - column;
      *y = 7;
   }

   // Front face (opposite DIN): columns 22-27
   // X stays at 0; Y decreases from 6 -> 1
   else
   {
      *x = 0;
      *y = 28 - column;
   }

   // Convert adjusted display row (0-7) into physical Z layer (7-0)
   // Display row 0 represents the top of the cube
   *z = LED_CUBE_SIZE - 1 - (size_t)row;
#endif

   return ESP_OK;
}

// Map an illuminated glyph pixel and assign its RGB color
static esp_err_t led_text_set_pixel(
   size_t column,
   int32_t row,
   led_text_style_t style,
   led_cube_color_t color
)
{
   size_t x, y, z;

   esp_err_t status = led_text_map_pixel(column, row, style, &x, &y, &z);
   if (status != ESP_OK) return status;

   return led_cube_set_voxel(x, y, z, color.red, color.green, color.blue);
}

// Draw one glyph at its current horizontal scroll position
static esp_err_t led_text_draw_glyph(
   const led_font_3x5_glyph_t *glyph,
   int32_t start_column,
   int32_t start_row,
   led_text_style_t style,
   led_cube_color_t color
)
{
   if (!glyph) return ESP_ERR_INVALID_ARG;

   const int32_t display_width = led_text_get_display_width(style);

   for (size_t row = 0; row < LED_FONT_3x5_HEIGHT; row++)
   {
      // Apply vertical offset and skip rows outside the display
      int32_t display_row = start_row + (int32_t)row;
      if (display_row < 0 || display_row >= LED_CUBE_SIZE) continue;

      for (size_t col = 0; col < LED_FONT_3x5_WIDTH; col++)
      {
         if (!glyph->glyph[row][col]) continue; // voxel is not lit

         // Apply horizontal position and skip pixels outside the display
         int32_t column = start_column + (int32_t)col;
         if (column < 0 || column >= display_width) continue;

         esp_err_t status = led_text_set_pixel((size_t)column, display_row, style, color);
         if (status != ESP_OK) return status;
      }
   }

   return ESP_OK;
}

// Draw the message from R -> L using current scroll offset
static esp_err_t led_text_draw_message(const led_text_config_t *config)
{
   if (!config) return ESP_ERR_INVALID_ARG;

   const int32_t display_width = led_text_get_display_width(config->style);

   for (size_t i = 0; config->message[i] != '\0'; i++)
   {
      const led_font_3x5_glyph_t *glyph =
         led_font_3x5_get_glyph(config->message[i]);

      if (!glyph) return ESP_ERR_INVALID_ARG;

      // Start beyond the right edge and move left as offset increases
      // Each character occupies three columns with a blank column in between
      int32_t start_column = display_width - s_scroll_offset
         + (int32_t)(i * LED_TEXT_CHARACTER_ADVANCE);

      // Preserve original vertical positioning
      int32_t start_row = LED_TEXT_TEST_MODE ? 1 : 2;

      if (config-> style == LED_TEXT_STYLE_WEAVE)
      {
         // Positive weave offsets move characters upward
         start_row -= led_text_get_weave_offset(i, &config->weave);

         // Keep entire glyph visible when clipping is disabled
         if (!config->weave.allow_clipping)
         {
            const int32_t max_start_row = LED_CUBE_SIZE - LED_FONT_3x5_HEIGHT;

            if (start_row < 0) start_row = 0;
            else if (start_row > max_start_row) start_row = max_start_row;
         }
      }

      esp_err_t status = led_text_draw_glyph(
         glyph, 
         start_column, 
         start_row,
         config->style, 
         config->character_colors[i]
      );
      if (status != ESP_OK) return status;
   }

   return ESP_OK;
}

// Advance scrolling text using the normal user configuration
esp_err_t led_effect_text_step(void)
{
   led_text_config_t config;

   esp_err_t status = led_text_get_config(&config);
   if (status != ESP_OK) return status;

   return led_effect_text_step_with_config(&config);
}

// Advance scrolling text using an independently supplied configuration
esp_err_t led_effect_text_step_with_config(
   const led_text_config_t *config
)
{
   if (config == NULL) return ESP_ERR_INVALID_ARG;

   esp_err_t status = ESP_OK;

   int64_t now = esp_timer_get_time();
   bool redraw = false;

   // Reset animation state when selected style changes
   if (config->style != s_last_style)
   {
      status = led_effect_text_init(true);
      if (status != ESP_OK) return status;

      s_last_style = config->style;
      now = esp_timer_get_time();
      redraw = true;
   }

   const int32_t display_width = led_text_get_display_width(config->style);

   // Calculate complete message width including character spacing
   int32_t message_width = (int32_t)strlen(config->message)
      * LED_TEXT_CHARACTER_ADVANCE - LED_TEXT_CHARACTER_SPACING;

   int32_t max_scroll = message_width + display_width;

   // Advance horizontal scroll independently of other animations
   if (now - s_last_scroll_time_us >= (int64_t)config->scroll_interval_ms * 1000)
   {
      s_last_scroll_time_us = now;

      s_scroll_offset++;
      if (s_scroll_offset > max_scroll) s_scroll_offset = 0;

      redraw = true;
   }

   // Advance vertical weaving
   if (config->style == LED_TEXT_STYLE_WEAVE)
   {
      if (now - s_last_weave_time_us >= (int64_t)config->weave.interval_ms * 1000)
      {
         s_last_weave_time_us = now;
         s_weave_phase++;
         redraw = true;
      }
   }

   // Update moving face depth independently of horizontal scrolling
   if (config->style == LED_TEXT_STYLE_MOVING_FACE)
   {
      if (led_text_update_depth(&config->depth, now)) redraw = true;
   }

   // Don't render when no animation position has changed
   if (!redraw) return ESP_OK;

   // Clear the previous frame before drawing the new position
   status = led_cube_clear();
   if (status != ESP_OK) return status;

   status = led_text_draw_message(config);
   if (status != ESP_OK) return status;

   return led_cube_show();
}