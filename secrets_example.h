// Copy this file to secrets.h (same folder) and fill in your values.
// Keep secrets.h out of git (.gitignore).
#pragma once

#define WIFI_SSID  "your-2.4GHz-wifi"          // ESP32 joins 2.4 GHz networks only
#define WIFI_PASS  "your-wifi-password"

// ThingsBoard device access token = MQTT username, password empty.
#define TB_HOST    "thingsboard.cloud"         // or your server IP / domain
#define TB_PORT    1883                        // plain MQTT for the checkpoint; TLS 8883 later
#define TB_TOKEN   "your-device-access-token"
