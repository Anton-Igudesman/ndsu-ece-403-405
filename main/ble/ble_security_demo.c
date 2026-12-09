#include "ble_security_demo.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static SemaphoreHandle_t s_demo_mutex = NULL;

// Current cybersecurity demonstration state
static ble_demo_state_t s_demo_state = BLE_DEMO_DISABLED;

// Track credential discovery for the connected participant
static bool s_data_read = false;
static uint16_t s_reader_conn_handle = 0;

// Pending activation event consumed by the LED task
static bool s_trigger_pending = false;

// Independent PWNED animation configuration
static const led_text_config_t s_pwned_config =
{
   .message = "PWNED!!!",
   .default_color = {255, 0, 0},
   .character_colors =
   {
      [0 ... LED_TEXT_MAX_LENGTH - 1] = {255, 0, 0}
   },
   .scroll_interval_ms = 150,
   .style = LED_TEXT_STYLE_MOVING_FACE,
   .depth =
   {
      .mode = LED_TEXT_DEPTH_BOUNCE,
      .fixed_depth = 0,
      .min_depth = 0,
      .max_depth = LED_CUBE_SIZE - 1,
      .interval_ms = 150
   }
};

// Initialize cybersecurity demonstration state and synchronization
esp_err_t ble_security_demo_init(void)
{
   // Prevent duplicate mutex creation
   if (s_demo_mutex != NULL) return ESP_OK;

   // Synchronize BLE, web server and LED tasks
   s_demo_mutex = xSemaphoreCreateMutex();
   if (s_demo_mutex == NULL) return ESP_ERR_NO_MEM;

   // Initialize demonstration in disabled state
   s_demo_state = BLE_DEMO_DISABLED;
   s_data_read = false;
   s_reader_conn_handle = 0;
   s_trigger_pending = false;

   return ESP_OK;
}

// Retrieve current challenge state
ble_demo_state_t ble_security_demo_get_state(void)
{
   if (s_demo_mutex == NULL) return BLE_DEMO_DISABLED;

   if (xSemaphoreTake(s_demo_mutex, portMAX_DELAY) != pdTRUE) return BLE_DEMO_DISABLED;

   ble_demo_state_t state = s_demo_state;

   xSemaphoreGive(s_demo_mutex);

   return state;
}

// Enable or disable the cybersecurity demonstration
esp_err_t ble_security_demo_set_enabled(bool enabled)
{
   if (s_demo_mutex == NULL) return ESP_ERR_INVALID_STATE;

   if (xSemaphoreTake(s_demo_mutex, portMAX_DELAY) != pdTRUE)
      return ESP_FAIL;

   // Select the requested demonstration state
   s_demo_state = enabled ? BLE_DEMO_ARMED : BLE_DEMO_DISABLED;

   // Clear previous participant state and pending activation
   s_data_read = false;
   s_reader_conn_handle = 0;
   s_trigger_pending = false;

   xSemaphoreGive(s_demo_mutex);

   return ESP_OK;
}

// Reset and rearm the cybersecurity challenge
esp_err_t ble_security_demo_reset(void)
{
   return ble_security_demo_set_enabled(true);
}

// Record which BLE participant accessed the demonstration data
void ble_security_demo_mark_read(uint16_t conn_handle)
{
   if (s_demo_mutex == NULL) return;

   if (xSemaphoreTake(s_demo_mutex, portMAX_DELAY) != pdTRUE) return;

   if (s_demo_state == BLE_DEMO_ARMED)
   {
      s_data_read = true;
      s_reader_conn_handle = conn_handle;
   }

   xSemaphoreGive(s_demo_mutex);
}

// Clear credential discovery state when the participant disconnects
void ble_security_demo_on_disconnect(uint16_t conn_handle)
{
   if (s_demo_mutex == NULL) return;

   if (xSemaphoreTake(s_demo_mutex, portMAX_DELAY) != pdTRUE) return;

   // Only clear discovery state belonging to the disconnected client
   if (s_data_read && s_reader_conn_handle == conn_handle)
   {
      s_data_read = false;
      s_reader_conn_handle = 0;
   }

   xSemaphoreGive(s_demo_mutex);
}

// Consume a pending PWNED activation event
bool ble_security_demo_take_trigger(void)
{
   if (s_demo_mutex == NULL) return false;

   if (xSemaphoreTake(s_demo_mutex, portMAX_DELAY) != pdTRUE) return false;

   bool pending = s_trigger_pending;

   // Consume the event so activation occurs only once
   s_trigger_pending = false;

   xSemaphoreGive(s_demo_mutex);

   return pending;
}

// Validate the complete challenge submission
static bool ble_security_demo_validate_submission(
   const char *submission,
   size_t length
)
{
   static const char expected[] = "LED-Cube:admin123:pwn";

   if (submission == NULL) return false;
   if (length != sizeof(expected) - 1U) return false;

   return memcmp(submission, expected, length) == 0;
}

// Validate participant submission and queue PWNED activation
esp_err_t ble_security_demo_submit(
   uint16_t conn_handle,
   const char *submission,
   size_t length
)
{
   if (submission == NULL || length == 0)
      return ESP_ERR_INVALID_ARG;

   if (s_demo_mutex == NULL) return ESP_ERR_INVALID_STATE;

   if (xSemaphoreTake(s_demo_mutex, portMAX_DELAY) != pdTRUE)
      return ESP_FAIL;

   esp_err_t status = ESP_OK;

   // Challenge must be armed and not previously completed
   if (s_demo_state != BLE_DEMO_ARMED)
      status = ESP_ERR_INVALID_STATE;

   // Participant must have accessed the readable characteristic
   else if (!s_data_read || s_reader_conn_handle != conn_handle)
      status = ESP_ERR_INVALID_STATE;

   // Verify the complete challenge submission
   else if (!ble_security_demo_validate_submission(submission, length))
      status = ESP_ERR_INVALID_ARG;

   // Record successful completion and queue activation
   else
   {
      s_demo_state = BLE_DEMO_TRIGGERED;
      s_trigger_pending = true;
   }

   xSemaphoreGive(s_demo_mutex);

   return status;
}

// Retrieve Base64-encoded demonstration data
esp_err_t ble_security_demo_get_data(
   char *data_out,
   size_t capacity
)
{
   static const char encoded[] =
      "TEVELUN1YmU6YWRtaW4xMjM6cHdu";

   if (data_out == NULL) return ESP_ERR_INVALID_ARG;
   if (capacity < sizeof(encoded)) return ESP_ERR_INVALID_SIZE;

   memcpy(data_out, encoded, sizeof(encoded));

   return ESP_OK;
}

// Retrieve independent PWNED text configuration
const led_text_config_t *ble_security_demo_get_text_config(void)
{
   return &s_pwned_config;
}