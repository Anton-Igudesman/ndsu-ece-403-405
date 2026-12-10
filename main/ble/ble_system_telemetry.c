#include "ble_system_telemetry.h"
#include "led_controller.h"

#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "driver/temperature_sensor.h"
#include "host/ble_hs.h"

static const char *LOG_TAG = "ble_system_telemetry";

/*
   System telemetry UUID assignments:

      3000 - System Diagnostics Service
      3001 - System uptime
      3002 - Available heap memory
      3003 - Internal chip temperature
      3004 - Active LED mode

   All UUIDs share the existing cybersecurity demo base.
*/

// System diagnostics service
static const ble_uuid128_t s_system_service_uuid =
   BLE_UUID128_INIT(
      0x91, 0x72, 0x43, 0xA6,
      0xB8, 0x25, 0x4D, 0xE1,
      0x83, 0xF2, 0x19, 0xC7,
      0x00, 0x30, 0xD4, 0xA1
   );

// System uptime characteristic
static const ble_uuid128_t s_system_uptime_uuid =
   BLE_UUID128_INIT(
      0x91, 0x72, 0x43, 0xA6,
      0xB8, 0x25, 0x4D, 0xE1,
      0x83, 0xF2, 0x19, 0xC7,
      0x01, 0x30, 0xD4, 0xA1
   );

// Available heap memory characteristic
static const ble_uuid128_t s_system_heap_uuid =
   BLE_UUID128_INIT(
      0x91, 0x72, 0x43, 0xA6,
      0xB8, 0x25, 0x4D, 0xE1,
      0x83, 0xF2, 0x19, 0xC7,
      0x02, 0x30, 0xD4, 0xA1
   );

// Internal chip temperature characteristic
static const ble_uuid128_t s_system_temperature_uuid =
   BLE_UUID128_INIT(
      0x91, 0x72, 0x43, 0xA6,
      0xB8, 0x25, 0x4D, 0xE1,
      0x83, 0xF2, 0x19, 0xC7,
      0x03, 0x30, 0xD4, 0xA1
   );

// Active LED mode characteristic
static const ble_uuid128_t s_system_led_mode_uuid =
   BLE_UUID128_INIT(
      0x91, 0x72, 0x43, 0xA6,
      0xB8, 0x25, 0x4D, 0xE1,
      0x83, 0xF2, 0x19, 0xC7,
      0x04, 0x30, 0xD4, 0xA1
   );

// System characteristic identifiers
typedef enum
{
   BLE_SYSTEM_UPTIME = 0,
   BLE_SYSTEM_HEAP,
   BLE_SYSTEM_TEMPERATURE,
   BLE_SYSTEM_LED_MODE,
   BLE_SYSTEM_NUM_CHARACTERISTICS
} ble_system_characteristic_t;

// GATT value handle for active LED mode notifications
static uint16_t s_led_mode_value_handle = 0;

// Internal temperature sensor hardware state
static temperature_sensor_handle_t s_temperature_handle = NULL;

// Convert the active LED mode into a human-readable name
static const char *ble_system_get_led_mode_name(void)
{
   switch (led_controller_get_mode())
   {
      case LED_MODE_OFF:
         return "Off";

      case LED_MODE_BLINK:
         return "Blink";

      case LED_MODE_FADE:
         return "Fade";

      case LED_MODE_BREATHE:
         return "Breathe";

      case LED_MODE_AUDIO_EQ:
         return "Digital EQ";

      case LED_MODE_ANALOG_PULSE:
         return "Analog Pulse";

      case LED_MODE_POCKETS:
         return "Pockets";

      case LED_MODE_COMMAND:
         return "Command";

      case LED_MODE_TEXT:
         return "Text Scrolling";

      case LED_MODE_PWNED:
         return "PWNED";

      default:
         return "Unknown";
   }
}

// Initialize the ESP32-S3 internal temperature sensor
static esp_err_t ble_system_temperature_init(void)
{
   temperature_sensor_config_t config =
      TEMPERATURE_SENSOR_CONFIG_DEFAULT(20, 100);

   esp_err_t status = temperature_sensor_install(
      &config,
      &s_temperature_handle
   );

   if (status != ESP_OK) return status;

   // Enable internal temperature measurements
   status = temperature_sensor_enable(s_temperature_handle);

   if (status != ESP_OK)
   {
      temperature_sensor_uninstall(s_temperature_handle);
      s_temperature_handle = NULL;

      return status;
   }

   return ESP_OK;
}

// Handle read requests for system diagnostics characteristics
static int ble_system_read_value(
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

   // Identify the requested system characteristic
   size_t characteristic = (size_t)(uintptr_t)arg;

   char value[32] = {0};
   int length = 0;

   switch (characteristic)
   {
      case BLE_SYSTEM_UPTIME:
      {
         // Convert system uptime from microseconds to seconds
         uint64_t uptime_seconds =
            (uint64_t)esp_timer_get_time() / 1000000ULL;

         length = snprintf(
            value,
            sizeof(value),
            "%llu s",
            (unsigned long long)uptime_seconds
         );

         break;
      }

      case BLE_SYSTEM_HEAP:
      {
         length = snprintf(
            value,
            sizeof(value),
            "%lu bytes",
            (unsigned long)esp_get_free_heap_size()
         );

         break;
      }

      case BLE_SYSTEM_TEMPERATURE:
      {
         if (s_temperature_handle == NULL)
            return BLE_ATT_ERR_UNLIKELY;

         float temperature = 0.0f;

         esp_err_t status = temperature_sensor_get_celsius(
            s_temperature_handle,
            &temperature
         );

         if (status != ESP_OK) return BLE_ATT_ERR_UNLIKELY;

         length = snprintf(
            value,
            sizeof(value),
            "%.1f C",
            temperature
         );

         break;
      }

      case BLE_SYSTEM_LED_MODE:
      {
         length = snprintf(
            value,
            sizeof(value),
            "%s",
            ble_system_get_led_mode_name()
         );

         break;
      }

      default:
         return BLE_ATT_ERR_UNLIKELY;
   }

   // Validate the formatted characteristic value
   if (length <= 0 || (size_t)length >= sizeof(value))
      return BLE_ATT_ERR_UNLIKELY;

   // Append the characteristic value to the BLE response
   if (os_mbuf_append(ctxt->om, value, length) != 0)
      return BLE_ATT_ERR_INSUFFICIENT_RES;

   return 0;
}

// Define system diagnostics service and its characteristics
static const struct ble_gatt_svc_def s_system_services[] =
{
   {
      .type = BLE_GATT_SVC_TYPE_PRIMARY,
      .uuid = &s_system_service_uuid.u,
      .characteristics = (struct ble_gatt_chr_def[])
      {
         {
            .uuid = &s_system_uptime_uuid.u,
            .access_cb = ble_system_read_value,
            .arg = (void *)(uintptr_t)BLE_SYSTEM_UPTIME,
            .flags = BLE_GATT_CHR_F_READ
         },
         {
            .uuid = &s_system_heap_uuid.u,
            .access_cb = ble_system_read_value,
            .arg = (void *)(uintptr_t)BLE_SYSTEM_HEAP,
            .flags = BLE_GATT_CHR_F_READ
         },
         {
            .uuid = &s_system_temperature_uuid.u,
            .access_cb = ble_system_read_value,
            .arg = (void *)(uintptr_t)BLE_SYSTEM_TEMPERATURE,
            .flags = BLE_GATT_CHR_F_READ
         },
         {
            .uuid = &s_system_led_mode_uuid.u,
            .access_cb = ble_system_read_value,
            .arg = (void *)(uintptr_t)BLE_SYSTEM_LED_MODE,
            .val_handle = &s_led_mode_value_handle,
            .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY
         },
         {0} // Characteristic array terminator
      }
   },
   {0} // Service array terminator
};

// Initialize system diagnostics and register the GATT service
esp_err_t ble_system_telemetry_init(void)
{
   // Initialize internal temperature sensor
   esp_err_t result = ble_system_temperature_init();

   if (result != ESP_OK)
   {
      ESP_LOGW(
         LOG_TAG,
         "Temperature sensor unavailable: %s",
         esp_err_to_name(result)
      );
   }

   // Calculate resources required by the system telemetry service
   int status = ble_gatts_count_cfg(s_system_services);
   if (status != 0)
   {
      ESP_LOGE(LOG_TAG, "ble_gatts_count_cfg failed: %d", status);
      return ESP_FAIL;
   }

   // Register system service and characteristic definitions
   status = ble_gatts_add_svcs(s_system_services);
   if (status != 0)
   {
      ESP_LOGE(LOG_TAG, "ble_gatts_add_svcs failed: %d", status);
      return ESP_FAIL;
   }

   ESP_LOGI(LOG_TAG, "System telemetry service initialized");

   return ESP_OK;
}

// Notify subscribed clients of the active LED operating mode
esp_err_t ble_system_telemetry_notify(void)
{
   if (s_led_mode_value_handle == 0)
      return ESP_ERR_INVALID_STATE;

   ble_gatts_chr_updated(s_led_mode_value_handle);

   return ESP_OK;
}