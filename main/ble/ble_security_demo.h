#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "text/led_text.h"

// Cybersecurity demonstration lifecycle
typedef enum
{
   BLE_DEMO_DISABLED = 0,
   BLE_DEMO_ARMED,
   BLE_DEMO_TRIGGERED
} ble_demo_state_t;

esp_err_t ble_security_demo_init(void);
ble_demo_state_t ble_security_demo_get_state(void);
esp_err_t ble_security_demo_set_enabled(bool enabled);
esp_err_t ble_security_demo_reset(void);

esp_err_t ble_security_demo_get_data(
   char *data_out,
   size_t capacity
);

// Validate participant challenge submission
esp_err_t ble_security_demo_submit(
   uint16_t conn_handle,
   const char *submission,
   size_t length
);

// Track successful demonstration data reads
void ble_security_demo_mark_read(uint16_t conn_handle);

// Clear connection-specific challenge state
void ble_security_demo_on_disconnect(uint16_t conn_handle);

// Consume a pending PWNED activation event
bool ble_security_demo_take_trigger(void);

// Retrieve independent PWNED text configuration
const led_text_config_t *ble_security_demo_get_text_config(void);