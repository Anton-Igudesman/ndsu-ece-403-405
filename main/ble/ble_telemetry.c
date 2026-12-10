#include <string.h>

#include "ble_telemetry.h"
#include "ble_gatt.h"
#include "ble_security_demo.h"
#include "ble_analog_telemetry.h"
#include "ble_dsp_telemetry.h"
#include "ble_system_telemetry.h"

#include "esp_log.h"

#include "dsp/spectrum_map.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nimble/nimble_npl.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "store/config/ble_store_config.h"

// frame_id, peak_bin, peak_hz_q (hi/lo), spectrum_bands = 12
#define BLE_TELEMETRY_ADV_PAYLOAD_LEN (4U + SPECTRUM_NUM_BANDS)

#define BLE_TELEMETRY_NOTIFY_INTERVAL_MS 500U

// -----------------------------------------
// -------- Function Prototypes ------------
// -----------------------------------------
static void ble_start_advertising(void);

// -----------------------------------------
// -------- Static Globals -----------------
// -----------------------------------------

static const char *LOG_TAG = "ble_telemetry";
static uint8_t s_own_addr_type = 0;
static bool s_ble_started = false;
static bool s_client_connected = false;
static struct ble_npl_callout s_notify_callout;

static ble_telemetry_snapshot_t s_latest_snapshot = {0};
static bool s_snapshot_valid = false; // Does this contain real data yet

// Protect shared DSP telemetry snapshot
static portMUX_TYPE s_snapshot_lock = portMUX_INITIALIZER_UNLOCKED;

// Update snapshot and helpers
static uint8_t quantize_band_level_to_u8(float normalized_level)
{
   if (normalized_level < 0.0f) normalized_level = 0.0f;
   if (normalized_level > 1.0f) normalized_level = 1.0f;

   // Convert 0->1 value to byte value and cast uint8
   float scaled_level = normalized_level * 255.0f;
   return (uint8_t)(scaled_level + 0.5f);
}

// Publish the latest DSP measurements for BLE telemetry
esp_err_t ble_telemetry_update_snapshot(
   uint16_t peak_bin,
   float peak_hz,
   const float *bands_norm,
   size_t num_bands
)
{
   if (bands_norm == NULL) return ESP_ERR_INVALID_ARG;
   if (num_bands != SPECTRUM_NUM_BANDS) return ESP_ERR_INVALID_ARG;

   // Prepare the next snapshot locally
   ble_telemetry_snapshot_t snapshot = {0};

   snapshot.peak_bin = peak_bin;

   // Clamp peak frequency to the supported range
   if (peak_hz < 0.0f) peak_hz = 0.0f;
   if (peak_hz > 65535.0f) peak_hz = 65535.0f;

   snapshot.peak_hz_q = (uint16_t)(peak_hz + 0.5f);

   // Quantize normalized spectrum bands
   for (size_t i = 0; i < SPECTRUM_NUM_BANDS; i++)
   {
      snapshot.band_level_q[i] =
         quantize_band_level_to_u8(bands_norm[i]);
   }

   // Publish the complete snapshot atomically
   portENTER_CRITICAL(&s_snapshot_lock);

   snapshot.frame_id = s_latest_snapshot.frame_id + 1U;
   s_latest_snapshot = snapshot;
   s_snapshot_valid = true;

   portEXIT_CRITICAL(&s_snapshot_lock);

   return ESP_OK;
}

// Retrieve a thread-safe copy of the latest DSP measurements
esp_err_t ble_telemetry_get_snapshot(
   ble_telemetry_snapshot_t *snapshot_out
)
{
   if (snapshot_out == NULL) return ESP_ERR_INVALID_ARG;

   // Protect shared snapshot during retrieval
   portENTER_CRITICAL(&s_snapshot_lock);

   bool valid = s_snapshot_valid;

   if (valid)
      *snapshot_out = s_latest_snapshot;

   portEXIT_CRITICAL(&s_snapshot_lock);

   if (!valid) return ESP_ERR_INVALID_STATE;

   return ESP_OK;
}

// Invalidate DSP telemetry when digital audio processing stops
void ble_telemetry_invalidate_snapshot(void)
{
   portENTER_CRITICAL(&s_snapshot_lock);

   s_snapshot_valid = false;

   portEXIT_CRITICAL(&s_snapshot_lock);
}

// Header definition for NimBLE defined function
void ble_store_config_init(void);

// Build BLE scan response from the latest DSP telemetry snapshot
static esp_err_t ble_set_scan_response_from_snapshot(void)
{
   ble_telemetry_snapshot_t snapshot = {0};

   // Retrieve a thread-safe copy of the latest measurements
   esp_err_t status = ble_telemetry_get_snapshot(&snapshot);

   // Clear previous scan response when DSP measurements are unavailable
   if (status == ESP_ERR_INVALID_STATE)
   {
      struct ble_hs_adv_fields empty_fields = {0};

      int result = ble_gap_adv_rsp_set_fields(&empty_fields);

      return (result == 0) ? ESP_OK : ESP_FAIL;
   }

   if (status != ESP_OK) return status;

   uint8_t telemetry_payload[BLE_TELEMETRY_ADV_PAYLOAD_LEN] = {0};

   telemetry_payload[0] = snapshot.frame_id;

   // Preserve the original 8-bit advertising field without wrapping
   telemetry_payload[1] = (snapshot.peak_bin > UINT8_MAX)
      ? UINT8_MAX
      : (uint8_t)snapshot.peak_bin;

   telemetry_payload[2] = (uint8_t)(snapshot.peak_hz_q & 0xFFU);
   telemetry_payload[3] = (uint8_t)((snapshot.peak_hz_q >> 8) & 0xFFU);

   for (size_t band_index = 0; band_index < SPECTRUM_NUM_BANDS; band_index++)
   {
      telemetry_payload[4 + band_index] =
         snapshot.band_level_q[band_index];
   }

   struct ble_hs_adv_fields scan_response_fields = {0};
   scan_response_fields.mfg_data = telemetry_payload;
   scan_response_fields.mfg_data_len = sizeof(telemetry_payload);

   int status_code = ble_gap_adv_rsp_set_fields(&scan_response_fields);
   if (status_code != 0) return ESP_FAIL;

   return ESP_OK;
}

// Handle BLE connection Lifecycle events
static int ble_gap_event_handler(
   struct ble_gap_event *event,
   void *arg
)
{
   (void)arg;

   switch(event->type)
   {
      case BLE_GAP_EVENT_CONNECT:
      {
         // Advertising broadcasts device presence and allows nearby clients
         // to initiate a BLE connection. Connectable advertising stops
         // automatically when a connection is established.
         // Do not restart advertising while connected so that only one
         // participant can access the cybersecurity demo at a time.
         if (event->connect.status == 0)
         {
            ESP_LOGI(
               LOG_TAG,
               "BLE client connected: handle=%u",
               (unsigned)event->connect.conn_handle
            );

               // Start periodic telemetry notifications
            s_client_connected = true;

            ble_npl_callout_reset(
               &s_notify_callout,
               ble_npl_time_ms_to_ticks32(BLE_TELEMETRY_NOTIFY_INTERVAL_MS)
            );
         }
         else
         {
            ESP_LOGW(
               LOG_TAG,
               "BLE connection failed: status=%d",
               event->connect.status
            );

            ble_start_advertising();
         }

         break;
      }

      case BLE_GAP_EVENT_DISCONNECT:
      {
         ESP_LOGI(
            LOG_TAG,
            "BLE client disconnected: reason=%d",
            event->disconnect.reason
         );

         // Stop periodic telemetry notifications
         s_client_connected = false;
         ble_npl_callout_stop(&s_notify_callout);

         // Clear discovery state for the disconnected participant
         ble_security_demo_on_disconnect(event->disconnect.conn.conn_handle);
         
         ble_start_advertising();

         break;
      }

      default:
         break;
   }

   return 0;
}

// Periodically notify subscribed BLE clients of updated telemetry
static void ble_telemetry_notify_callback(
   struct ble_npl_event *event
)
{
   (void)event;

   // Stop scheduling notifications when no client is connected
   if (!s_client_connected) return;

   // Publish updated analog voltage measurements
   esp_err_t status = ble_analog_telemetry_notify();

   if (status != ESP_OK)
      ESP_LOGW(LOG_TAG, "Analog notification failed: %d", status);

   // Publish updated DSP measurements
   status = ble_dsp_telemetry_notify();

   if (status != ESP_OK)
      ESP_LOGW(LOG_TAG, "DSP notification failed: %d", status);

   // Publish active LED operating mode
   status = ble_system_telemetry_notify();

   if (status != ESP_OK)
      ESP_LOGW(LOG_TAG, "System notification failed: %d", status);

   // Schedule the next telemetry update
   ble_npl_callout_reset(
      &s_notify_callout,
      ble_npl_time_ms_to_ticks32(BLE_TELEMETRY_NOTIFY_INTERVAL_MS)
   );
}

// Host-side GAP config converted into on-air advertising behavior
static void ble_start_advertising(void)
{
   struct ble_hs_adv_fields adv_fields = {0}; // Advertising data
   struct ble_gap_adv_params adv_params = {0}; // Radio behavior settings

   const char *device_name = ble_svc_gap_device_name();

   // Make beacon discoverable and mark as BLE only
   adv_fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;

   // Put complete device name in adv packet
   adv_fields.name = (uint8_t *)device_name;
   adv_fields.name_len = (uint8_t)strlen(device_name);
   adv_fields.name_is_complete = 1;

   int status_code = ble_gap_adv_set_fields(&adv_fields);
   
   if (status_code != 0)
   {
      ESP_LOGE(
         LOG_TAG, 
         "ble_gap_adv_set_fields failed: status_code=%d", 
         status_code);
      return;
   }

   esp_err_t status = ble_set_scan_response_from_snapshot();
   if (status != ESP_OK)
   {
      ESP_LOGE(LOG_TAG, "ble_set_scan_response_from_snapshot failed");
      return;
   }

   // Allow nearby BLE devices to discover and initiate connections
   adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
   adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

   // Start advertising and register connection lifecycle callback
   status_code = ble_gap_adv_start(
      s_own_addr_type, 
      NULL,                // Accept connections from any peer
      BLE_HS_FOREVER, 
      &adv_params,         // Behavior flags
      ble_gap_event_handler,
      NULL
   );

   if (status_code != 0)
   {
      ESP_LOGE(
         LOG_TAG, 
         "ble_gap_adv_start failed: status_code=%d", 
         status_code);
      return;
   }

   ESP_LOGI(LOG_TAG, "advertising started");
}

// BLE initialize -> BLE on-air
static void ble_on_sync(void)
{
   // Select local BLE identity address type
   int status_code = ble_hs_id_infer_auto(
      0, 
      &s_own_addr_type // Write resolved address into module state
   );

   if (status_code != 0)
   {
      ESP_LOGE(
         LOG_TAG, 
         "ble_hs_id_infer_auto failed: status_code=%d", 
         status_code
      );
   }

   ble_start_advertising();
}

static void ble_host_task(void *param)
{
   (void)param;

   ESP_LOGI(LOG_TAG, "nimble host task started");

   // Blocking host loop: processes BLE host events until stack is stopped
   nimble_port_run();

   // Cleanup hook after host loop exits
   vTaskDelete(NULL);
}

static void nimble_host_config_init(void)
{
   // Set host callbacks
   ble_hs_cfg.sync_cb = ble_on_sync;
   ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
   ble_store_config_init();

   // Initialize periodic telemetry notification scheduler
   ble_npl_callout_init(
      &s_notify_callout,
      nimble_port_get_dflt_eventq(),
      ble_telemetry_notify_callback,
      NULL
   );
}

esp_err_t ble_telemetry_init(void)
{
   // NimBLE host stack init
   esp_err_t status = nimble_port_init();
   if (status != ESP_OK) return status;

   // Initialize GAP service
   ble_svc_gap_init();

   // Initialize standard GATT and custom demonstration services
   status = ble_gatt_init();
   if (status != ESP_OK) return status;

   // Set GAP device name
   int status_code = ble_svc_gap_device_name_set("rtos_ble_led");
   if (status_code != 0) return ESP_FAIL;

   nimble_host_config_init();

   return ESP_OK;
}

esp_err_t ble_telemetry_start(void)
{
   if (s_ble_started) return ESP_OK;

   BaseType_t create_status = xTaskCreate(
      ble_host_task,
      "ble_host_task",
      4096,             // Minimal host loop bring-up
      NULL,
      5,                // High priority app task
      NULL
   );

   // Do not mark BLE started if the host task could not be created
   if (create_status != pdPASS) return ESP_FAIL;

   // Guard against duplicate host task creation 
   s_ble_started = true;

   return ESP_OK;
}