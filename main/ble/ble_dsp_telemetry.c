#include "ble_dsp_telemetry.h"
#include "ble_telemetry.h"

#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "esp_log.h"
#include "host/ble_hs.h"

static const char *LOG_TAG = "ble_dsp_telemetry";

/*
   DSP telemetry UUID assignments:

      2000 - DSP Telemetry Service
      2001 - Peak frequency
      2002 - Peak FFT bin
      2003 - Normalized spectrum bands

   All UUIDs share the existing cybersecurity demo base.
*/

// DSP telemetry service
static const ble_uuid128_t s_dsp_service_uuid =
   BLE_UUID128_INIT(
      0x91, 0x72, 0x43, 0xA6,
      0xB8, 0x25, 0x4D, 0xE1,
      0x83, 0xF2, 0x19, 0xC7,
      0x00, 0x20, 0xD4, 0xA1
   );

// Peak frequency characteristic
static const ble_uuid128_t s_dsp_peak_hz_uuid =
   BLE_UUID128_INIT(
      0x91, 0x72, 0x43, 0xA6,
      0xB8, 0x25, 0x4D, 0xE1,
      0x83, 0xF2, 0x19, 0xC7,
      0x01, 0x20, 0xD4, 0xA1
   );

// Peak FFT bin characteristic
static const ble_uuid128_t s_dsp_peak_bin_uuid =
   BLE_UUID128_INIT(
      0x91, 0x72, 0x43, 0xA6,
      0xB8, 0x25, 0x4D, 0xE1,
      0x83, 0xF2, 0x19, 0xC7,
      0x02, 0x20, 0xD4, 0xA1
   );

// Normalized spectrum bands characteristic
static const ble_uuid128_t s_dsp_bands_uuid =
   BLE_UUID128_INIT(
      0x91, 0x72, 0x43, 0xA6,
      0xB8, 0x25, 0x4D, 0xE1,
      0x83, 0xF2, 0x19, 0xC7,
      0x03, 0x20, 0xD4, 0xA1
   );

// DSP characteristic identifiers
typedef enum
{
   BLE_DSP_PEAK_HZ = 0,
   BLE_DSP_PEAK_BIN,
   BLE_DSP_BANDS,
   BLE_DSP_NUM_CHARACTERISTICS
} ble_dsp_characteristic_t;

// GATT value handles assigned during service registration
static uint16_t s_dsp_value_handles[BLE_DSP_NUM_CHARACTERISTICS] = {0};

// Handle read requests for DSP telemetry characteristics
static int ble_dsp_read_value(
   uint16_t conn_handle,
   uint16_t attr_handle,
   struct ble_gatt_access_ctxt *ctxt,
   void *arg
)
{
   (void)conn_handle;
   (void)attr_handle;

   if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR)
      return BLE_ATT_ERR_UNLIKELY;

   // Identify the requested DSP characteristic
   size_t characteristic = (size_t)(uintptr_t)arg;

   if (characteristic >= BLE_DSP_NUM_CHARACTERISTICS)
      return BLE_ATT_ERR_UNLIKELY;

   // Retrieve a synchronized DSP snapshot
   ble_telemetry_snapshot_t snapshot = {0};

   esp_err_t status = ble_telemetry_get_snapshot(&snapshot);

   // Report inactive DSP processing instead of stale measurements
   if (status == ESP_ERR_INVALID_STATE)
   {
      static const char inactive[] = "Inactive";

      return os_mbuf_append(
         ctxt->om,
         inactive,
         sizeof(inactive) - 1U
      ) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
   }

   if (status != ESP_OK) return BLE_ATT_ERR_UNLIKELY;

   char value[32] = {0};
   int length = 0;

   // Format the requested DSP measurement
   switch (characteristic)
   {
      case BLE_DSP_PEAK_HZ:
      {
         length = snprintf(
            value,
            sizeof(value),
            "%u Hz",
            (unsigned)snapshot.peak_hz_q
         );

         break;
      }

      case BLE_DSP_PEAK_BIN:
      {
         length = snprintf(
            value,
            sizeof(value),
            "%u",
            (unsigned)snapshot.peak_bin
         );

         break;
      }

      case BLE_DSP_BANDS:
      {
         // Encode eight quantized bands as hexadecimal text
         for (size_t i = 0; i < SPECTRUM_NUM_BANDS; i++)
         {
            int written = snprintf(
               value + length,
               sizeof(value) - (size_t)length,
               "%02X",
               (unsigned)snapshot.band_level_q[i]
            );

            if (written != 2) return BLE_ATT_ERR_UNLIKELY;

            length += written;
         }

         break;
      }

      default:
         return BLE_ATT_ERR_UNLIKELY;
   }

   if (length <= 0 || (size_t)length >= sizeof(value))
      return BLE_ATT_ERR_UNLIKELY;

   // Append the characteristic value to the BLE response
   if (os_mbuf_append(ctxt->om, value, length) != 0)
      return BLE_ATT_ERR_INSUFFICIENT_RES;

   return 0;
}

// Define DSP telemetry service and its characteristics
static const struct ble_gatt_svc_def s_dsp_services[] =
{
   {
      .type = BLE_GATT_SVC_TYPE_PRIMARY,
      .uuid = &s_dsp_service_uuid.u,
      .characteristics = (struct ble_gatt_chr_def[])
      {
         {
            .uuid = &s_dsp_peak_hz_uuid.u,
            .access_cb = ble_dsp_read_value,
            .arg = (void *)(uintptr_t)BLE_DSP_PEAK_HZ,
            .val_handle = &s_dsp_value_handles[BLE_DSP_PEAK_HZ],
            .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY
         },
         {
            .uuid = &s_dsp_peak_bin_uuid.u,
            .access_cb = ble_dsp_read_value,
            .arg = (void *)(uintptr_t)BLE_DSP_PEAK_BIN,
            .val_handle = &s_dsp_value_handles[BLE_DSP_PEAK_BIN],
            .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY
         },
         {
            .uuid = &s_dsp_bands_uuid.u,
            .access_cb = ble_dsp_read_value,
            .arg = (void *)(uintptr_t)BLE_DSP_BANDS,
            .val_handle = &s_dsp_value_handles[BLE_DSP_BANDS],
            .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY
         },
         {0} // Characteristic array terminator
      }
   },
   {0} // Service array terminator
};

// Register DSP telemetry service with the NimBLE GATT server
esp_err_t ble_dsp_telemetry_init(void)
{
   // Calculate resources required by the DSP telemetry service
   int status = ble_gatts_count_cfg(s_dsp_services);
   if (status != 0)
   {
      ESP_LOGE(LOG_TAG, "ble_gatts_count_cfg failed: %d", status);
      return ESP_FAIL;
   }

   // Register DSP service and characteristic definitions
   status = ble_gatts_add_svcs(s_dsp_services);
   if (status != 0)
   {
      ESP_LOGE(LOG_TAG, "ble_gatts_add_svcs failed: %d", status);
      return ESP_FAIL;
   }

   ESP_LOGI(LOG_TAG, "DSP telemetry service initialized");

   return ESP_OK;
}

// Notify subscribed clients of updated DSP measurements
esp_err_t ble_dsp_telemetry_notify(void)
{
   // Verify that all characteristic handles have been assigned
   for (size_t i = 0; i < BLE_DSP_NUM_CHARACTERISTICS; i++)
   {
      if (s_dsp_value_handles[i] == 0)
         return ESP_ERR_INVALID_STATE;
   }

   // Signal updated values to subscribed BLE clients
   for (size_t i = 0; i < BLE_DSP_NUM_CHARACTERISTICS; i++)
      ble_gatts_chr_updated(s_dsp_value_handles[i]);

   return ESP_OK;
}