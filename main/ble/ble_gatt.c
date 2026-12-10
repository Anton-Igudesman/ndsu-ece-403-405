#include "ble_gatt.h"
#include "ble_security_demo.h"
#include "ble_analog_telemetry.h"
#include "ble_dsp_telemetry.h"
#include "ble_system_telemetry.h"

#include <string.h>

#include "esp_log.h"
#include "host/ble_hs.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *LOG_TAG = "ble_gatt";

/*
   Custom 128-bit UUIDs used to identify the BLE cybersecurity
   demonstration service and its associated GATT characteristics.

   a1d40000-c719-f283-e14d-25b8a6437291
   a1d40001-c719-f283-e14d-25b8a6437291
   a1d40002-c719-f283-e14d-25b8a6437291

   Each UUID shares a common base, with a unique identifier
   distinguishing its purpose:

      0000 - Cybersecurity demonstration service
      0001 - Readable data characteristic
      0002 - Writable keyword characteristic
*/

// Demo cybersecurity service
static const ble_uuid128_t s_demo_service_uuid =
   BLE_UUID128_INIT(
      0x91, 0x72, 0x43, 0xA6,
      0xB8, 0x25, 0x4D, 0xE1,
      0x83, 0xF2, 0x19, 0xC7,
      0x00, 0x00, 0xD4, 0xA1
   );

// Readable data characteristic
static const ble_uuid128_t s_demo_data_uuid =
   BLE_UUID128_INIT(
      0x91, 0x72, 0x43, 0xA6,
      0xB8, 0x25, 0x4D, 0xE1,
      0x83, 0xF2, 0x19, 0xC7,
      0x01, 0x00, 0xD4, 0xA1
   );

// Writable challenge keyword characteristic
static const ble_uuid128_t s_demo_keyword_uuid =
   BLE_UUID128_INIT(
      0x91, 0x72, 0x43, 0xA6,
      0xB8, 0x25, 0x4D, 0xE1,
      0x83, 0xF2, 0x19, 0xC7,
      0x02, 0x00, 0xD4, 0xA1
   );

// Handle read requests for the demonstration data characteristic
static int ble_gatt_read_demo_data(
   uint16_t conn_handle,
   uint16_t attr_handle,
   struct ble_gatt_access_ctxt *ctxt,
   void *arg
)
{
   (void)attr_handle; // Identify accessed GATT attribute
   (void)arg; // Required application-defined callback argument

   // Verify the client is performing a characteristic read
   if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) return BLE_ATT_ERR_UNLIKELY;

   // Retrieve encoded demo data
   char data[64] = {0};

   esp_err_t status = ble_security_demo_get_data(
      data,
      sizeof(data)
   );
   if (status != ESP_OK) return BLE_ATT_ERR_UNLIKELY;

   // Append the characteristic value to the BLE response
   int result = os_mbuf_append(
      ctxt->om,
      data,
      strlen(data)
   );

   if (result != 0) return BLE_ATT_ERR_INSUFFICIENT_RES;

   // Record successful credential discovery
   ble_security_demo_mark_read(conn_handle);

   return 0;
}

// Handle write requests for the demonstration keyword characteristic
static int ble_gatt_write_demo_keyword(
   uint16_t conn_handle,
   uint16_t attr_handle,
   struct ble_gatt_access_ctxt *ctxt,
   void *arg
)
{
   (void)attr_handle;
   (void)arg;

   // Verify that the client is performing a characteristic write
   if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return BLE_ATT_ERR_UNLIKELY;

   // Retrieve the total length of submitted data
   uint16_t length = OS_MBUF_PKTLEN(ctxt->om);

   // Reject empty or oversized submissions
   char submission[64] = {0};

   if (length == 0 || length >= sizeof(submission)) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;

   // Copy the submitted data from NimBLE buffer into submission variable
   int result = os_mbuf_copydata(
      ctxt->om,
      0,
      length,
      submission
   );

   if (result != 0) return BLE_ATT_ERR_UNLIKELY;

   // Validate submission and queue PWNED activation
   esp_err_t status = ble_security_demo_submit(
      conn_handle,
      submission,
      length
   );

   if (status == ESP_ERR_INVALID_STATE) return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
   if (status == ESP_ERR_INVALID_ARG) return BLE_ATT_ERR_VALUE_NOT_ALLOWED;
   if (status != ESP_OK) return BLE_ATT_ERR_UNLIKELY;

   return 0;
}

// Define cybersecurity demo service and characteristics
static const struct ble_gatt_svc_def s_demo_services[] = 
{
   {
      .type = BLE_GATT_SVC_TYPE_PRIMARY, // Service classification
      .uuid = &s_demo_service_uuid.u, // Parent service UUID
      .characteristics = (struct ble_gatt_chr_def[])
      {
         {
            .uuid = &s_demo_data_uuid.u, // Characteristic identifier
            .access_cb = ble_gatt_read_demo_data,
            .flags = BLE_GATT_CHR_F_READ 
         },
         {
            .uuid = &s_demo_keyword_uuid.u,
            .access_cb = ble_gatt_write_demo_keyword,
            .flags = BLE_GATT_CHR_F_WRITE
         },
         {0} // Characteristic array terminator
      }
   },
   {0} // Service array terminator
};

// Initialize the standard GATT service
esp_err_t ble_gatt_init(void)
{
   ble_svc_gatt_init();

   // Calculate resources required by the custom GATT service
   int status = ble_gatts_count_cfg(s_demo_services);
   if (status != 0)
   {
      ESP_LOGE(LOG_TAG, "ble_gatts_count_cfg failed: %d", status);
      return ESP_FAIL;
   }

   // Register custom service and characteristic definitions
   status = ble_gatts_add_svcs(s_demo_services);
   if (status != 0)
   {
      ESP_LOGE(LOG_TAG, "ble_gatts_add_svcs failed: %d", status);
      return ESP_FAIL;
   }

   // Register analog telemetry service
   esp_err_t result = ble_analog_telemetry_init();
   if (result != ESP_OK) return result;

   // Register DSP telemetry service
   result = ble_dsp_telemetry_init();
   if (result != ESP_OK) return result;

   // Register system diagnostics service
   result = ble_system_telemetry_init();
   if (result != ESP_OK) return result;

   ESP_LOGI(LOG_TAG, "Gatt service initialized");

   return ESP_OK;
}