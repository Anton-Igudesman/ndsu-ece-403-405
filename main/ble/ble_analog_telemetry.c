#include "ble_analog_telemetry.h"
#include "analog_audio.h"

#include <stdio.h>
#include <string.h>
#include <stdint.h>

#include "esp_log.h"
#include "host/ble_hs.h"

static const char *LOG_TAG = "ble_analog_telemetry";

/*
   Analog telemetry UUID assignments:

      1000 - Analog Telemetry Service
      1001 - Low-frequency voltage  (GPIO 4)
      1002 - Mid-frequency voltage  (GPIO 5)
      1003 - High-frequency voltage (GPIO 6)

   All UUIDs share the existing cybersecurity demo base.
*/

// Analog telemetry service
static const ble_uuid128_t s_analog_service_uuid =
   BLE_UUID128_INIT(
      0x91, 0x72, 0x43, 0xA6,
      0xB8, 0x25, 0x4D, 0xE1,
      0x83, 0xF2, 0x19, 0xC7,
      0x00, 0x10, 0xD4, 0xA1
   );

// Low-frequency voltage characteristic
static const ble_uuid128_t s_analog_low_uuid =
   BLE_UUID128_INIT(
      0x91, 0x72, 0x43, 0xA6,
      0xB8, 0x25, 0x4D, 0xE1,
      0x83, 0xF2, 0x19, 0xC7,
      0x01, 0x10, 0xD4, 0xA1
   );

// Mid-frequency voltage characteristic
static const ble_uuid128_t s_analog_mid_uuid =
   BLE_UUID128_INIT(
      0x91, 0x72, 0x43, 0xA6,
      0xB8, 0x25, 0x4D, 0xE1,
      0x83, 0xF2, 0x19, 0xC7,
      0x02, 0x10, 0xD4, 0xA1
   );

// High-frequency voltage characteristic
static const ble_uuid128_t s_analog_high_uuid =
   BLE_UUID128_INIT(
      0x91, 0x72, 0x43, 0xA6,
      0xB8, 0x25, 0x4D, 0xE1,
      0x83, 0xF2, 0x19, 0xC7,
      0x03, 0x10, 0xD4, 0xA1
   );

// GATT value handles assigned by NimBLE during service registration
static uint16_t s_analog_value_handles[ANALOG_AUDIO_NUM_BANDS] = {0};

// Handle read requests for analog voltage characteristics
static int ble_analog_read_voltage(
   uint16_t conn_handle,
   uint16_t attr_handle,
   struct ble_gatt_access_ctxt *ctxt,
   void *arg
)
{
   (void)conn_handle;
   (void)attr_handle;

   // Verify that the client is performing a characteristic read
   if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR)
      return BLE_ATT_ERR_UNLIKELY;

   // Retrieve the analog band associated with this characteristic
   size_t band = (size_t)(uintptr_t)arg;

   if (band >= ANALOG_AUDIO_NUM_BANDS)
      return BLE_ATT_ERR_UNLIKELY;

   // Acquire calibrated ADC voltage measurements
   int voltages_mv[ANALOG_AUDIO_NUM_BANDS] = {0};

   esp_err_t status = analog_audio_read_voltage(
      voltages_mv,
      ANALOG_AUDIO_NUM_BANDS
   );

   if (status != ESP_OK) return BLE_ATT_ERR_UNLIKELY;

   // Format the selected voltage as human-readable text
   char value[16] = {0};

   int length = snprintf(
      value,
      sizeof(value),
      "%d mV",
      voltages_mv[band]
   );

   if (length < 0 || (size_t)length >= sizeof(value))
      return BLE_ATT_ERR_UNLIKELY;

   // Append the formatted voltage to the BLE response
   int result = os_mbuf_append(
      ctxt->om,
      value,
      length
   );

   if (result != 0) return BLE_ATT_ERR_INSUFFICIENT_RES;

   return 0;
}

// Define analog telemetry service and its characteristics
static const struct ble_gatt_svc_def s_analog_services[] =
{
   {
      .type = BLE_GATT_SVC_TYPE_PRIMARY,
      .uuid = &s_analog_service_uuid.u,
      .characteristics = (struct ble_gatt_chr_def[])
      {
         {
            .uuid = &s_analog_low_uuid.u,
            .access_cb = ble_analog_read_voltage,
            .arg = (void *)(uintptr_t)ANALOG_AUDIO_LOW,
            .val_handle = &s_analog_value_handles[ANALOG_AUDIO_LOW],
            .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY
         },
         {
            .uuid = &s_analog_mid_uuid.u,
            .access_cb = ble_analog_read_voltage,
            .arg = (void *)(uintptr_t)ANALOG_AUDIO_MID,
            .val_handle = &s_analog_value_handles[ANALOG_AUDIO_MID],
            .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY
         },
         {
            .uuid = &s_analog_high_uuid.u,
            .access_cb = ble_analog_read_voltage,
            .arg = (void *)(uintptr_t)ANALOG_AUDIO_HIGH,
            .val_handle = &s_analog_value_handles[ANALOG_AUDIO_HIGH],
            .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY
         },
         {0} // Characteristic array terminator
      }
   },
   {0} // Service array terminator
};

// Register analog telemetry service with the NimBLE GATT server
esp_err_t ble_analog_telemetry_init(void)
{
   // Calculate resources required by the analog telemetry service
   int status = ble_gatts_count_cfg(s_analog_services);
   if (status != 0)
   {
      ESP_LOGE(LOG_TAG, "ble_gatts_count_cfg failed: %d", status);
      return ESP_FAIL;
   }

   // Register analog service and characteristic definitions
   status = ble_gatts_add_svcs(s_analog_services);
   if (status != 0)
   {
      ESP_LOGE(LOG_TAG, "ble_gatts_add_svcs failed: %d", status);
      return ESP_FAIL;
   }

   ESP_LOGI(LOG_TAG, "Analog telemetry service initialized");

   return ESP_OK;
}

// Notify subscribed clients of updated analog voltage measurements
esp_err_t ble_analog_telemetry_notify(void)
{
   // Verify that all characteristic handles have been assigned
   for (size_t i = 0; i < ANALOG_AUDIO_NUM_BANDS; i++)
   {
      if (s_analog_value_handles[i] == 0)
         return ESP_ERR_INVALID_STATE;
   }

   // Signal updated values to subscribed BLE clients
   for (size_t i = 0; i < ANALOG_AUDIO_NUM_BANDS; i++)
      ble_gatts_chr_updated(s_analog_value_handles[i]);

   return ESP_OK;
}