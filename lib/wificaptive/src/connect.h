#pragma once

#include <WiFiType.h>
#include <esp_arduino_version.h>

// The pinned join and fallback use the Arduino 3 station API.
#if defined(TRMNL_LOCAL_SERVER) && ESP_ARDUINO_VERSION_MAJOR >= 3
#define TRMNL_WIFI_REJOIN
#endif

#include "wifi-helpers.h"
#include "wifi-types.h"

WifiConnectionResult initiateConnectionAndWaitForOutcome(const WifiCredentials credentials, bool saved = false);
wl_status_t waitForConnectResult(uint32_t timeout, const WifiEventData &eventData, bool ignoreLocalLeave = false);
void disableWpa2Enterprise();
