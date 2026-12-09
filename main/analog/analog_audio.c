#include "analog_audio.h"

#include <stdbool.h>

#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// ADC channels connected to hardware filter outputs
static const adc_channel_t s_adc_channels[ANALOG_AUDIO_NUM_BANDS] = 
{
   ADC_CHANNEL_3, // Low - GPIO 4
   ADC_CHANNEL_4, // Mid - GPIO 5
   ADC_CHANNEL_5, // High - GPIO 6
};

// ADC hardware state
static adc_oneshot_unit_handle_t s_adc_handle = NULL;

// Independent calibration handle for each analog input
static adc_cali_handle_t s_adc_cali_handles[ANALOG_AUDIO_NUM_BANDS] = {0};

// Protect shared ADC acquisition and calibration
static SemaphoreHandle_t s_adc_mutex = NULL;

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

// Initialize curve-fitting calibration for each analog ADC channel
static esp_err_t analog_audio_configure_calibration(void)
{
   for (size_t i = 0; i < ANALOG_AUDIO_NUM_BANDS; i++)
   {
      adc_cali_curve_fitting_config_t calibration_config =
      {
         .unit_id = ADC_UNIT_1,
         .chan = s_adc_channels[i],
         .atten = ADC_ATTEN_DB_12,
         .bitwidth = ADC_BITWIDTH_12
      };

      esp_err_t status = adc_cali_create_scheme_curve_fitting(
         &calibration_config,
         &s_adc_cali_handles[i]
      );

      // Release previously created calibration handles on failure
      if (status != ESP_OK)
      {
         for (size_t j = 0; j < i; j++)
         {
            adc_cali_delete_scheme_curve_fitting(s_adc_cali_handles[j]);
            s_adc_cali_handles[j] = NULL;
         }

         return status;
      }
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

   // Create mutex to protect shared ADC access
   if (s_adc_mutex == NULL)
   {
      s_adc_mutex = xSemaphoreCreateMutex();
      if (s_adc_mutex == NULL) return ESP_ERR_NO_MEM;
   }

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

   // Initialize calibration for all three ADC channels
   status = analog_audio_configure_calibration();
   if (status != ESP_OK)
   {
      adc_oneshot_del_unit(s_adc_handle);
      s_adc_handle = NULL;
      return status;
   }

   s_initialized = true;

   return ESP_OK;
}

// Acquire raw ADC measurements from all three analog inputs
static esp_err_t analog_audio_read_raw(
   int *raw_out
)
{
   if (raw_out == NULL) return ESP_ERR_INVALID_ARG;
   if (!s_initialized || s_adc_mutex == NULL)
      return ESP_ERR_INVALID_STATE;

   int raw_values[ANALOG_AUDIO_NUM_BANDS] = {0};

   // Acquire exclusive access to ADC hardware
   if (xSemaphoreTake(s_adc_mutex, portMAX_DELAY) != pdTRUE)
      return ESP_FAIL;

   esp_err_t status = ESP_OK;

   for (size_t i = 0; i < ANALOG_AUDIO_NUM_BANDS; i++)
   {
      status = adc_oneshot_read(
         s_adc_handle,
         s_adc_channels[i],
         &raw_values[i]
      );

      if (status != ESP_OK) break;
   }

   // Release ADC access even if acquisition failed
   xSemaphoreGive(s_adc_mutex);

   if (status != ESP_OK) return status;

   // Publish measurements only after all three readings succeed
   for (size_t i = 0; i < ANALOG_AUDIO_NUM_BANDS; i++)
      raw_out[i] = raw_values[i];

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

   int raw_values[ANALOG_AUDIO_NUM_BANDS] = {0};

   // Acquire raw measurements using the shared ADC helper
   esp_err_t status = analog_audio_read_raw(raw_values);
   if (status != ESP_OK) return status;

   // Normalize each successfully acquired ADC measurement
   for (size_t i = 0; i < ANALOG_AUDIO_NUM_BANDS; i++)
      bands_norm_out[i] = analog_audio_normalize(raw_values[i]);

   return ESP_OK;
}

// Read calibrated voltage measurements from all three analog inputs
esp_err_t analog_audio_read_voltage(
   int *voltages_mv_out,
   size_t num_bands
)
{
   if (voltages_mv_out == NULL ||
      num_bands != ANALOG_AUDIO_NUM_BANDS) return ESP_ERR_INVALID_ARG;

   int raw_values[ANALOG_AUDIO_NUM_BANDS] = {0};
   int voltages_mv[ANALOG_AUDIO_NUM_BANDS] = {0};

   // Acquire raw measurements using the shared ADC helper
   esp_err_t status = analog_audio_read_raw(raw_values);
   if (status != ESP_OK) return status;

   // Acquire exclusive access to calibration handles
   if (xSemaphoreTake(s_adc_mutex, portMAX_DELAY) != pdTRUE)
      return ESP_FAIL;

   // Convert raw ADC measurements into calibrated millivolts
   for (size_t i = 0; i < ANALOG_AUDIO_NUM_BANDS; i++)
   {
      status = adc_cali_raw_to_voltage(
         s_adc_cali_handles[i],
         raw_values[i],
         &voltages_mv[i]
      );

      if (status != ESP_OK) break;
   }

   // Release calibration access even if conversion failed
   xSemaphoreGive(s_adc_mutex);

   if (status != ESP_OK) return status;

   // Publish voltages only after all conversions succeed
   for (size_t i = 0; i < ANALOG_AUDIO_NUM_BANDS; i++)
      voltages_mv_out[i] = voltages_mv[i];

   return ESP_OK;
}