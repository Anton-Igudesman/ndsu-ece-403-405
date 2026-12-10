#include <stdint.h>
#include <stdbool.h>
#include <driver/i2s_std.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_err.h"
#include "esp_log.h"

// Custom headers
#include "led/led_protocol.h"
#include "led/led_cube.h"
#include "led/led_cube_rmt.h"
#include "led/led_controller.h"
#include "led/led_cube_renderer.h"
#include "ble/ble_telemetry.h"
#include "ble_security_demo.h"
#include "dsp/audio_buffer.h"
#include "dsp/fft_engine.h"
#include "dsp/audio_dsp_pipeline.h"
#include "analog/analog_audio.h"
#include "test/self_test.h"
#include "test/gpio4_scope_test.h"
#include "test/led_matrix_test.h"
#include "common/app_log.h"
#include "common/app_system.h"
#include "wifi_ap.h"
#include "web_server.h"

_Static_assert(AUDIO_FRAME_SIZE == 1024, "Unexpected AUDIO_FRAME_SIZE");
_Static_assert(AUDIO_FRAME_SIZE == FFT_FRAME_SIZE,
"AUDIO_FRAME_SIZE must equal FFT_FRAME_SIZE");

#define DSP_SELF_TEST_MODE 0
#define WEB_START_ON_BOOT 1
#define DSP_DEBUG_LOGS 0
#define MIC_DEBUG_MONITOR 0 // 1 enables debug mode for mic input
#define LED_MATRIX_TEST_MODE 0
#define LED_EFFECT_TEST_MODE 0 // 1 = cycle through effects excluding audio EQ vis
#define LED_RMT_SINGLE_CHANNEL_TEST 0 // 1 = Layer 0 only, 0 = production RMT
#define GPIO4_SCOPE_TEST_MODE 0 // Set to 1 to run GPIO4 scope test only
#define GPIO4_SCOPE_TEST_STEADY_HIGH 0 // 1 = steady HIGH, 0 = 1 Hz square wave
#define LED_AUDIO_QUEUE_LEN 1U // Queue consists of 1 processed audio frame
#define LED_CMD_QUEUE_LEN 8
#define LED_TASK_CORE_ID 1

// ---------------------------------
// ---- LED layer data outputs -----
// ---------------------------------
#define CUBE_LAYER_0_GPIO GPIO_NUM_7
#define CUBE_LAYER_1_GPIO GPIO_NUM_15
#define CUBE_LAYER_2_GPIO GPIO_NUM_16
#define CUBE_LAYER_3_GPIO GPIO_NUM_17
#define CUBE_LAYER_4_GPIO GPIO_NUM_18
#define CUBE_LAYER_5_GPIO GPIO_NUM_8
#define CUBE_LAYER_6_GPIO GPIO_NUM_9
#define CUBE_LAYER_7_GPIO GPIO_NUM_10

// ---------------------------------
// -- Pin assignment for I2S mic ---
// ---------------------------------

#define MIC_I2S_BCLK_GPIO GPIO_NUM_21
#define MIC_I2S_WS_GPIO   GPIO_NUM_47
#define MIC_I2S_DIN_GPIO  GPIO_NUM_2

// ---------------------------------
// -- Analog audio filter inputs ---
// ---------------------------------

#define AUDIO_LOW_ADC_GPIO  GPIO_NUM_4
#define AUDIO_MID_ADC_GPIO  GPIO_NUM_5
#define AUDIO_HIGH_ADC_GPIO GPIO_NUM_6

static const gpio_num_t s_cube_layer_gpios[LED_CUBE_SIZE] =
{
   CUBE_LAYER_0_GPIO,
   CUBE_LAYER_1_GPIO,
   CUBE_LAYER_2_GPIO,
   CUBE_LAYER_3_GPIO,
   CUBE_LAYER_4_GPIO,
   CUBE_LAYER_5_GPIO,
   CUBE_LAYER_6_GPIO,
   CUBE_LAYER_7_GPIO
};

static const char *LOG_TAG = "rtos_ble_led";
static i2s_chan_handle_t s_i2s_rx_chan = NULL;
static uint32_t s_fft_frame_counter = 0; // Frame counter for rate-limited logs

typedef struct
{
   float bands_norm[SPECTRUM_NUM_BANDS];
} led_audio_frame_t;

static QueueHandle_t s_led_audio_queue = NULL;

// ----------------------------------------------------------- 
// -------------------- Module Scope -------------------------
// -----------------------------------------------------------

static void log_effect_status(const char *op, esp_err_t status)
{
   if (status == ESP_OK) ESP_LOGI(LOG_TAG, "%s: ESP_OK", op);
   else ESP_LOGE(LOG_TAG, "%s: %s", op, esp_err_to_name(status));
}

// Initialize microphone
static esp_err_t mic_i2s_init(void)
{
   i2s_chan_config_t channel_config = I2S_CHANNEL_DEFAULT_CONFIG(
      I2S_NUM_AUTO,
      I2S_ROLE_MASTER
   );

   esp_err_t status = i2s_new_channel(&channel_config, NULL, &s_i2s_rx_chan);
   if (status != ESP_OK) return status;

   // Hardware config and pinout
   i2s_std_config_t std_config = 
   {
      // Max freq = sample_rate / 2
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(48000),
      .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
         I2S_DATA_BIT_WIDTH_32BIT,
         I2S_SLOT_MODE_MONO
      ),
      .gpio_cfg = 
      {
         .mclk = I2S_GPIO_UNUSED,
         .bclk = MIC_I2S_BCLK_GPIO,
         .ws = MIC_I2S_WS_GPIO,
         .dout = I2S_GPIO_UNUSED,
         .din = MIC_I2S_DIN_GPIO,
         .invert_flags = 
         {
            .mclk_inv = false,
            .bclk_inv = false,
            .ws_inv = false,
         },
      },
   };

   // L/R pint tied to GND => LEFT channel mono mode
   std_config.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;
   status = i2s_channel_init_std_mode(s_i2s_rx_chan, &std_config);
   if (status != ESP_OK) return status;
   
   return ESP_OK;
}

// Reads I2S chunk, converts samples, pushes into audio buffer
static esp_err_t mic_read_and_push_samples(void)
{
   int32_t raw_samples[256];
   size_t bytes_read = 0;

   esp_err_t status = i2s_channel_read(
      s_i2s_rx_chan,
      raw_samples,
      sizeof(raw_samples),
      &bytes_read,
      pdMS_TO_TICKS(1000)
   );

   if (status != ESP_OK) return status; 

   // How many 32 bit samples do we have so far - 256 max
   size_t sample_count = bytes_read / sizeof(int32_t);

   for (size_t i = 0; i < sample_count; i++)
   {
      int32_t sample32 = raw_samples[i] >> 8; // align 24-bit payload to bits [23:0]

      // If 23-bit sign bit is 1
      if ((sample32 & 0x00800000) != 0) sample32 |= 0xFF000000;

      // Downscale to int16_t for current audio buffer/FFT path
      int16_t sample16 = (int16_t)(sample32 >> 8); // Proper resolution reduction
      audio_buffer_push_sample(sample16);
   }

   return ESP_OK;
}


static void led_task(void *arg)
{
   (void)arg;
   led_audio_frame_t latest_audio = {0};

   while (true)
   {
      // Non-blocking read of latest audio frame - keep last value if none available
      (void)xQueueReceive(s_led_audio_queue, &latest_audio, 0);



      esp_err_t status;

      #if LED_MATRIX_TEST_MODE

         // Process transitions and Command Mode through the LED controller
         if (led_controller_is_transitioning() ||
            led_controller_get_mode() == LED_MODE_COMMAND)
            status = led_controller_dispatch_active_mode(latest_audio.bands_norm);
         else
            // Continue test rendering during normal operation
            status = led_matrix_test_render_eq(latest_audio.bands_norm);
            //status = led_matrix_test_walk();

      #else

         #if LED_EFFECT_TEST_MODE
            // Advance automated effect test sequence
            status = led_matrix_test_cycle_effects();
            if (status != ESP_OK) log_effect_status("led_matrix_test_cycle_effects", status);
         #endif

         // Consume successful BLE challenge and activate PWNED mode
         if (ble_security_demo_take_trigger())
         {
            status = led_controller_set_mode(LED_MODE_PWNED);

            if (status != ESP_OK)
               app_log_error(LOG_TAG, "PWNED mode activation", status);
         }

         // Cancel active or pending PWNED after admin disable
         if (ble_security_demo_get_state() != BLE_DEMO_TRIGGERED)
         {
            status = led_controller_cancel_pwned();

            if (status != ESP_OK)
               app_log_error(LOG_TAG, "PWNED mode cancellation", status);
         }

         // Production rendering always uses the LED controller
         status = led_controller_dispatch_active_mode(latest_audio.bands_norm);

      #endif

      if (status != ESP_OK)
         log_effect_status("led_task", status);

      #if LED_MATRIX_TEST_MODE
         // Advance on physical pixel every 500 ms
         vTaskDelay(pdMS_TO_TICKS(10));
      #else
         // Run LED mode updates every 10 ms
         vTaskDelay(pdMS_TO_TICKS(10));
      #endif
   }
}


static void audio_publish_bands_to_led_queue(const float *bands_norm)
{
   if (bands_norm == NULL) return;

   led_audio_frame_t frame_msg = {0};

   // Copy current normalized bands into queue payload snapshot
   for (size_t band_index = 0; band_index < SPECTRUM_NUM_BANDS; band_index++)
   {
      frame_msg.bands_norm[band_index] = bands_norm[band_index];
   }

   // Overwrite stale frame if queue already has one
   if (xQueueOverwrite(s_led_audio_queue, &frame_msg) != pdPASS)
   {
      ESP_LOGW(LOG_TAG, "xQueueOverwrite failed");
   }
}

static bool audio_should_continue_no_frame_path(
   esp_err_t process_status,
   bool frame_processed,
   uint32_t *no_frame_count
)
{
   if (no_frame_count == NULL) return false;

   if (process_status == ESP_ERR_NOT_FOUND
      || (process_status == ESP_OK && !frame_processed)
   )
   {
      (*no_frame_count)++;

      if (((*no_frame_count) % 200U) == 0U) 
      {
         ESP_LOGW(LOG_TAG, "no full frame yet (count=%lu)", (unsigned long)(*no_frame_count));
      }

      vTaskDelay(pdMS_TO_TICKS(2));
      return true;
   }

   return false;
}

static void audio_log_dsp_debug(const float *bands_norm)
{
   if (bands_norm == NULL) return;

   ESP_LOGI(LOG_TAG, "bands_norm: [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f]",
      bands_norm[0], bands_norm[1], bands_norm[2], bands_norm[3],
      bands_norm[4], bands_norm[5], bands_norm[6], bands_norm[7]);

   float peak_hz = 0.0f;
   size_t peak_bin = 0;
   float peak_mag = 0.0f;

   esp_err_t status = audio_dsp_get_peak_frequency(&peak_hz, &peak_bin, &peak_mag);
   if (status == ESP_OK)
   {
      ESP_LOGI(LOG_TAG, "fft_peak: bin=%u hz=%.2f mag=%.2f",
         (unsigned)peak_bin,
         peak_hz,
         peak_mag);
   }
   
   else app_log_error(LOG_TAG, "audio_dsp_get_peak_frequency", status);

   float band_peak_hz[SPECTRUM_NUM_BANDS] = {0};
   float band_peak_mag[SPECTRUM_NUM_BANDS] = {0};

   status = audio_dsp_get_band_peak_frequency(
      band_peak_hz,
      band_peak_mag,
      SPECTRUM_NUM_BANDS);

   if (status == ESP_OK)
   {
      ESP_LOGI(LOG_TAG,
         "band_peaks_hz: [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f, %.1f, %.1f]",
         band_peak_hz[0], band_peak_hz[1], band_peak_hz[2], band_peak_hz[3],
         band_peak_hz[4], band_peak_hz[5], band_peak_hz[6], band_peak_hz[7]);

      ESP_LOGI(LOG_TAG,
         "band_peaks_mag: [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f, %.1f, %.1f]",
         band_peak_mag[0], band_peak_mag[1], band_peak_mag[2], band_peak_mag[3],
         band_peak_mag[4], band_peak_mag[5], band_peak_mag[6], band_peak_mag[7]);
   }
   else app_log_error(LOG_TAG, "audio_dsp_get_band_peak_frequency", status);
   

   status = self_test_log_eq_columns_text(bands_norm, SPECTRUM_NUM_BANDS, LED_CUBE_SIZE);
   if (status != ESP_OK) app_log_error(LOG_TAG, "self_test_log_eq_columns_text", status);
}

typedef struct
{
   TaskHandle_t waiting_task;
   esp_err_t status;
} led_rmt_init_context_t;

static void led_rmt_init_task(void *arg)
{
   led_rmt_init_context_t *context = arg;

   context->status = led_cube_rmt_init(
      s_cube_layer_gpios,
      LED_CUBE_SIZE,
      LED_RMT_SINGLE_CHANNEL_TEST
   );

   xTaskNotifyGive(context->waiting_task);
   vTaskDelete(NULL);
}

static esp_err_t led_cube_hardware_init(void)
{
   esp_err_t status = led_cube_init();
   if (status != ESP_OK) return status;

   led_rmt_init_context_t context =
   {
      .waiting_task = xTaskGetCurrentTaskHandle(),
      .status = ESP_FAIL
   };

   // Interrupts stay on the allocating core, away from WiFi and BLE on core 0.
   if (xTaskCreatePinnedToCore(
      led_rmt_init_task,
      "led_rmt_init",
      4096,
      &context,
      5,
      NULL,
      LED_TASK_CORE_ID
   ) != pdPASS) return ESP_ERR_NO_MEM;

   ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
   return context.status;
}

// Extract targeted stats for BLE advertisement
static void audio_update_ble_snapshot(const float *bands_norm)
{
   if (bands_norm == NULL) return;

   float peak_hz = 0.0f;
   size_t peak_bin = 0;
   float peak_mag = 0.0f;

   esp_err_t status = audio_dsp_get_peak_frequency(&peak_hz, &peak_bin, &peak_mag);
   if (status != ESP_OK)
   {
      app_log_error(LOG_TAG, "audio_dsp_get_peak_frequency", status);
      return;
   }

   status = ble_telemetry_update_snapshot(
      (uint8_t)peak_bin,
      peak_hz,
      bands_norm,
      SPECTRUM_NUM_BANDS
   );

   if (status != ESP_OK) app_log_error(LOG_TAG, "ble_telemetry_update_snapshot", status);
}

// Determine whether digital audio processing is required
static bool digital_audio_processing_required(void)
{
   #if LED_MATRIX_TEST_MODE
      return true;
   #else
      return led_controller_get_mode() == LED_MODE_AUDIO_EQ ||
         audio_dsp_is_calibrating();
   #endif
}

// Live mic -> audio buffer -> FFT -> bands
static void audio_fft_live_task(void *arg)
{
   (void)arg;
   audio_buffer_init();

   esp_err_t status = fft_engine_init();
   app_log_error(LOG_TAG, "fft_engine_init", status);
   if (status != ESP_OK)
   {
      vTaskDelete(NULL);
      return;
   }

   static uint32_t s_no_frame_count = 0;
   bool microphone_active = false;
   while (true)
   {
      // Stop acquisition and DSP processing when not required
      if (!digital_audio_processing_required())
      {
         if (microphone_active)
         {
            status = i2s_channel_disable(s_i2s_rx_chan);

            if (status != ESP_OK)
            {
               app_log_error(LOG_TAG, "i2s_channel_disable", status);
               vTaskDelay(pdMS_TO_TICKS(50));
               continue;
            }

            microphone_active = false;

            // Discard any unconsumed audio frame
            xQueueReset(s_led_audio_queue);

            ESP_LOGI(LOG_TAG, "Digital audio processing stopped");
         }

         vTaskDelay(pdMS_TO_TICKS(50));
         continue;
      }

      if (!microphone_active)
      {
         audio_buffer_init();
         audio_dsp_reset_processing_state();

         s_no_frame_count = 0;
         s_fft_frame_counter = 0;

         status = i2s_channel_enable(s_i2s_rx_chan);

         if (status != ESP_OK)
         {
            app_log_error(LOG_TAG, "i2s_channel_enable", status);
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
         }

         microphone_active = true;

         ESP_LOGI(LOG_TAG, "Digital audio processing started");
      }
      status = mic_read_and_push_samples();
      if (status != ESP_OK)
      {
         app_log_error(LOG_TAG, "mic_read_and_push_samples", status);
         vTaskDelay(2);
         continue;
      }

      float bands_norm[SPECTRUM_NUM_BANDS] = {0};
      bool frame_processed = false;

      status = audio_dsp_process_ready_frame(bands_norm, &frame_processed);
      
      if (audio_should_continue_no_frame_path(
         status, 
         frame_processed,
         &s_no_frame_count)) continue;

      if (status != ESP_OK)
      {
         app_log_error(LOG_TAG, "process_ready_audio_frame", status);
         vTaskDelay(pdMS_TO_TICKS(2));
         continue;
      }

      s_no_frame_count = 0;
      s_fft_frame_counter++;
      audio_publish_bands_to_led_queue(bands_norm);
      audio_update_ble_snapshot(bands_norm); // Data for BLE advertisement packet

      // Throttle DSP/log path: keep 1 in 8 processed frames for display/log
      if ((s_fft_frame_counter % 8U) != 0U)
      {
         vTaskDelay(pdMS_TO_TICKS(5));
         continue;
      }

      #if DSP_DEBUG_LOGS 
      audio_log_dsp_debug(bands_norm);
      //#else 
      //if ((s_fft_frame_counter % 64U) == 0U) ESP_LOGI(LOG_TAG, "audio frame processed");
      #endif

      // Always yield so IDLE task can run and feed watchdog
      vTaskDelay(5);
   }
}

void app_main(void)
{
   #if DSP_SELF_TEST_MODE
      ESP_LOGI(LOG_TAG, "Running DSP self-test...");

      esp_err_t self_test_status = self_test_run_all();

      if (self_test_status != ESP_OK)
      {
         ESP_LOGE(
            LOG_TAG,
            "DSP self-test FAILED: %s",
            esp_err_to_name(self_test_status)
         );
      }
      else
      {
         ESP_LOGI(LOG_TAG, "DSP self-test PASSED");
      }
      
      return;
   #endif

   #if GPIO4_SCOPE_TEST_MODE
   esp_err_t gpio_test_status = gpio4_scope_test_start(GPIO4_SCOPE_TEST_STEADY_HIGH != 0);
   if (gpio_test_status != ESP_OK)
   {
      ESP_LOGE(LOG_TAG, "gpio4_scope_test_start failed: %s", esp_err_to_name(gpio_test_status));
   }
   return;
   #endif

   // Initialize shared non-volatile storage used by system services
   esp_err_t status = app_system_init_nvs();

   if (status != ESP_OK)
   {
      ESP_LOGE(
         LOG_TAG,
         "app_system_init_nvs failed: %s",
         esp_err_to_name(status)
      );

      return;
   }

   // Load persistent digital audio calibration
   status = audio_dsp_load_calibration();

   if (status != ESP_OK)
   {
      ESP_LOGW(
         LOG_TAG,
         "Digital calibration unavailable: %s",
         esp_err_to_name(status)
      );
   }

   // Initialize eight physical LED layers and logical cube interface
   status = led_cube_hardware_init();

   if (status != ESP_OK)
   {
      ESP_LOGE(
         LOG_TAG,
         "led_cube_hardware_init failed: %s",
         esp_err_to_name(status)
      );
      return;
   }

   // Initialize shared EQ configuration
   status = led_cube_renderer_eq_init();
   if (status != ESP_OK)
   {
      ESP_LOGE(
         LOG_TAG,
         "led_cube_renderer_eq_init failed: %s",
         esp_err_to_name(status)
      );
      return;
   }

   // Initialize independent Analog Pulse configuration
   status = led_cube_renderer_analog_init();

   if (status != ESP_OK)
   {
      app_log_error(LOG_TAG, "led_cube_renderer_analog_init", status);
      return;
   }

   // Initialize LED controller with default startup mode
   status = led_controller_init(LED_MODE_OFF);
   if (status != ESP_OK)
   {
      ESP_LOGE(
         LOG_TAG,
         "led_controller_init failed: %s",
         esp_err_to_name(status)
      );
      return;
   }

   // Initialize cybersecurity demo state
   status = ble_security_demo_init();
   if (status != ESP_OK)
   {
      app_log_error(LOG_TAG, "ble_security_demo_init", status);
      return;
   }

   // Initialize WiFi AP subsystem
   status = wifi_ap_init();
   if (status != ESP_OK)
   {
      ESP_LOGE(
         LOG_TAG,
         "wifi_ap_init faild %s:",
         esp_err_to_name(status)
      );
      return;
   }

   #if WEB_START_ON_BOOT

      // Dev mode: start web network at boot
      status = wifi_ap_start();
      if (status != ESP_OK)
      {
         ESP_LOGE(
            LOG_TAG,
            "wifi_ap_start failed %s",
            esp_err_to_name(status)
         );
         return;
      }

      // Start HTTP server after WiFi AP is available
      status = web_server_start();
      if (status != ESP_OK)
      {
         ESP_LOGE(
            LOG_TAG,
            "web_server_start failed: %s",
            esp_err_to_name(status)
         );
         return;
      }
   #endif

   status = mic_i2s_init();
   app_log_error(LOG_TAG, "mic_i2s_init", status);
   if (status != ESP_OK) return;

   // Initialize ADC hardware for analog audio inputs
   status = analog_audio_init();

   if (status != ESP_OK)
   {
      app_log_error(LOG_TAG, "analog_audio_init", status);
      return;
   }

   // Mailbox queue for latest DSP-normalized band frame -> LED task
   s_led_audio_queue = xQueueCreate(LED_AUDIO_QUEUE_LEN, sizeof(led_audio_frame_t));
   if (s_led_audio_queue == NULL)
   {
      ESP_LOGE(LOG_TAG, "Failed to create s_led_audio_queue");
      return;
   }

   // Initialize BLE beacon
   status = ble_telemetry_init();

   if (status != ESP_OK) ESP_LOGE(LOG_TAG, "ble_telemetry_init failed: %s", esp_err_to_name(status));
   else
   {
      status = ble_telemetry_start();
      if (status != ESP_OK) ESP_LOGE(LOG_TAG, "ble_telemetry_start failed: %s", esp_err_to_name(status));
   }

   #if MIC_DEBUG_MONITOR
   // Enable microphone acquisition for standalone debugging
   status = i2s_channel_enable(s_i2s_rx_chan);

   if (status != ESP_OK)
   {
      app_log_error(LOG_TAG, "i2s_channel_enable", status);
      return;
   }

   status = self_test_start_mic_monitor(s_i2s_rx_chan);
   if (status != ESP_OK)
   {
      ESP_LOGE(LOG_TAG, "self_test_start_mic_monitor failed: %s", esp_err_to_name(status));
      return;
   }

   return;
   #endif

   if (xTaskCreatePinnedToCore(audio_fft_live_task, "audio_fft_live_task", 6144, NULL, 4, NULL, 1) != pdPASS)
   {
      ESP_LOGE(LOG_TAG, "Failed to create audio_fft_live_task");
      return;
   }

   if (xTaskCreatePinnedToCore(led_task, "led_task", 4096, NULL, 5, NULL, LED_TASK_CORE_ID) != pdPASS)
   {
      ESP_LOGE(LOG_TAG, "Failed to create led_task");
      return;
   }  
}


