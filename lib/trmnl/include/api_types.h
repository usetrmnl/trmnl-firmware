#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

#include "hardware_types.h"
#include "special_function.h"
#include "trmnl_log.h"

enum class ApiSetupOutcome { Ok, DeserializationError, StatusError };

struct ApiSetupResponse {
  ApiSetupOutcome outcome;
  uint16_t status;
  String api_key;
  String friendly_id;
  String image_url;
  String message;
  bool is_paired; // linked to an account already; false when the server does not send it
};

enum class ApiDisplayOutcome {
  Ok,
  DeserializationError,
};

struct ApiDisplayResponse {
  ApiDisplayOutcome outcome;
  String error_detail;
  uint64_t status;
  String image_url;
  uint32_t image_url_timeout;
  String filename;
  bool update_firmware;
  bool maximum_compatibility;
  String firmware_url;
  uint64_t refresh_rate;
  uint32_t temp_profile;
  bool missing_clock_fix; // TRMNL X: drive the right edge columns (FastEPD enableClockFix)
  bool reset_firmware;
  SPECIAL_FUNCTION special_function;
  String action;
  String verbose_logging;
  uint32_t power_good_timeout; // milliseconds FastEPD waits for panel power good; 0 = firmware default (60 s)
  bool features_present;       // false: the answer has no "features" array, and the saved feature flags stay
  uint32_t features;           // the feature flags the answer turns on, a bit per FeatureFlag
  bool keep_wifi_on; // wait for the next check-in awake with Wi-Fi connected, not in deep sleep
  uint32_t refresh_rate_ms; // overrides refresh_rate when set, so a live session can check in under a second
};

struct ApiDisplayInputs {
  String baseUrl;
  String apiKey;
  String friendlyId;
  String updateSource;
  uint32_t refreshRate;
  String macAddress;
  float batteryVoltage;
  ChargingStatus chargingStatus;
#ifdef BOARD_TRMNL_X
  int batteryCount;
  int batteryCurrent;
  int currentBatteryCapacity;
  int maxBatteryCapacity;
  float batteryTemperature;
  int stateOfCharge;
  int stateOfHealth;
  // Real gas-gauge (Impedance Track) readings, gathered for comparison even
  // when BYPASS_BQ27427_SOC makes stateOfCharge/etc. above an approximation.
  int gaugeSoc;
  int gaugeHealth;
  int gaugeCapacityRemain;
  int gaugeCapacityFull;
#endif
  String firmwareVersion;
  String firmwareCommit;
  String model;
  String panelId; // EPD revision as hex; empty = unknown (header omitted)
  int rssi;
  String wifiBand;
  int displayWidth;
  int displayHeight;
  SPECIAL_FUNCTION specialFunction;
  bool specialFunctionChosen; // picked on the device: the header names it instead of saying "true"
  UsbStatus usbStatus;
  bool imageCached;
  int prevWakeTime;
  String resetReason; // esp_reset_reason_t name of this boot, e.g. ESP_RST_PANIC
  String diagnostics; // readings under test, as an RFC 8941 dictionary; empty = header omitted
};

using ApiSetupInputs = ApiDisplayInputs;

struct ApiLogInputs {
  String macAddress;
  String apiKey;
};

typedef struct {
  char current_image[100];
  char current_error_message[100];
} ScreenStatus;

typedef struct DeviceStatusStamp {
  int8_t wifi_rssi_level;
  char wifi_status[30];
  uint32_t refresh_rate;
  uint32_t time_since_last_sleep;
  char current_fw_version[10];
  char special_function[100];
  float battery_voltage;
  char wakeup_reason[30];
  uint32_t free_heap_size;
  uint32_t max_alloc_size;

  ScreenStatus screen_status;

} DeviceStatusStamp;

struct LogWithDetails {
  DeviceStatusStamp deviceStatusStamp;
  time_t timestamp;
  int codeline;
  const char *sourceFile;
  const char *logMessage;
  uint32_t logId;
  String filenameCurrent;
  String filenameNew;
  bool logRetry;
  int retryAttempt;
  LogLevel level;
};
