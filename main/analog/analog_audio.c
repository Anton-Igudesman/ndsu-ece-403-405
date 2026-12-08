#include "analog_audio.h"

#include <stdbool.h>

#include "esp_adc/adc_oneshot.h"

// ADC channels connected to hardware filter outputs
static const adc_channel_t s_adc_channels[ANALOG_AUDIO_NUM_BANDS] = 
{
   ADC_CHANNEL_3, // Low - GPIO 4
   ADC_CHANNEL_4, // Mid - GPIO 5
   ADC_CHANNEL_5, // High - GPIO 6
};

// ADC hardware state
static adc_oneshot_unit_handle_t s_adc_handle = NULL;
static bool s_initialized = false;

// Initial row ADC normalization thresholds
#define ANALOG_AUDIO_NOISE_FLOOR 50
#define ANALOG_AUDIO_MAX_RAW 4095

// Configure all three hardware-filtered ADC channels
static esp_err_t analog_audio_configure_channels(void)
{
   adc_oneshot_chan_cfg_t channel_config =
   {
      .bitwidth = ADC_BITWIDTH_12,
      .atten = ADC_ATTEN_DB_12
   };

   for (size_t i = 0; i < ANALOG_AUDIO_NUM_BANDS; i++)
   {
      esp_err_t status = adc_oneshot_config_channel(
         s_adc_handle,
         s_adc_channels[i],
         &channel_config
      );

      if (status != ESP_OK) return status;
   }

   return ESP_OK;
}

// Normalize raw ADC amplitude into the range 0.0 to 1.0
static float analog_audio_normalize(int raw)
{
   // Return zero for readings at or below minimum threshold
   if (raw <= ANALOG_AUDIO_NOISE_FLOOR) return 0.0f;

   // Clamp maximum amplitude
   if (raw >= ANALOG_AUDIO_MAX_RAW) return 1.0f;

   // Normalize the usable signal range
   return (float)(raw - ANALOG_AUDIO_NOISE_FLOOR) /
      (float)(ANALOG_AUDIO_MAX_RAW - ANALOG_AUDIO_NOISE_FLOOR);
}

// Initialize ADC1 and configure all three analog filter inputs
esp_err_t analog_audio_init(void)
{
   if (s_initialized) return ESP_OK;

   // Configure ADC1 for oneshot conversions
   adc_oneshot_unit_init_cfg_t unit_config =
   {
      .unit_id = ADC_UNIT_1,
      .ulp_mode = ADC_ULP_MODE_DISABLE
   };

   esp_err_t status = adc_oneshot_new_unit(
      &unit_config,
      &s_adc_handle
   );

   if (status != ESP_OK) return status;

   // Configure ADC channels and release resources on failure
   status = analog_audio_configure_channels();
   if (status != ESP_OK)
   {
      adc_oneshot_del_unit(s_adc_handle);
      s_adc_handle = NULL;
      return status;
   }

   s_initialized = true;

   return ESP_OK;
}

// Read and normalize all three analog frequency bands
esp_err_t analog_audio_read(
   float *bands_norm_out,
   size_t num_bands
)
{
   if (bands_norm_out == NULL ||
      num_bands != ANALOG_AUDIO_NUM_BANDS) return ESP_ERR_INVALID_ARG;

   if (!s_initialized) return ESP_ERR_INVALID_STATE;

   float bands[ANALOG_AUDIO_NUM_BANDS] = {0};

   // Read each hardware-filtered ADC channel
   for (size_t i = 0; i < ANALOG_AUDIO_NUM_BANDS; i++)
   {
      int raw = 0;

      esp_err_t status = adc_oneshot_read(
         s_adc_handle,
         s_adc_channels[i],
         &raw
      );

      if (status != ESP_OK) return status;

      bands[i] = analog_audio_normalize(raw);
   }

   // Update output only after all three readings succeed
   for (size_t i = 0; i < ANALOG_AUDIO_NUM_BANDS; i++)
      bands_norm_out[i] = bands[i];

   return ESP_OK;
}