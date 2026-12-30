#include <Arduino.h>
#include <ArduinoLog.h>
#include <WifiCaptive.h>
#include <battery.h>
#include <board_config.h>
#include <button.h>
#include <display.h>
#include <filesystem.h>
#include <globals.h>
#include <misc/buzzer.h>
#include <misc/sensor.h>
#include <pins.h>
#include <power.h>
#include <preferences_persistence.h>
#include <sleep_session.h>
#include <touch_i2c_lock.h>
#include <trmnl_log.h>
#include <wake_init.h>

#include "messages.h"

#ifdef BOARD_TRMNL_X
#include <Wire.h>

#include "touchbar_actions.h"
#else
// Create stub functions for the touchbar workaround
void iqs323_task_i2c_lock(void) {}
void iqs323_task_i2c_unlock(void) {}
#endif // !BOARD_TRMNL_X

void wait_for_serial() {
#ifdef WAIT_FOR_SERIAL
  int idx = 0;
  unsigned long start = millis();
  while (millis() - start < 2000) {
    if (Serial) break;
    delay(100);
    idx++;
  }
  Log_info("## Waited for serial.. %d ms", idx * 100);
#endif
}

uint32_t bootEarly(void) {
#ifdef BOARD_SEEED_STICKY
  pinMode(45, OUTPUT); // power hold (DATA)
  pinMode(46, OUTPUT); // power lock (CLK)
  digitalWrite(45, 1);
  digitalWrite(46, 0);
  digitalWrite(46, 1); // Hold the battery power enabled for after the user releases the power button
#endif
#ifdef BOARD_TRMNL_X
  uint32_t init_time = esp_cpu_get_cycle_count() / esp_rom_get_cpu_ticks_per_us();
#else
  uint32_t init_time = micros();
  startup_time = init_time / 1000L; // convert to milliseconds
#endif
  awake_time_limit_start();
  // Serial logging is on when the portal or the server turned it on (on by default in dev firmware)
  bool verbose_logging = read_verbose_logging();
  set_verbose_logging(verbose_logging);
#ifdef WAIT_FOR_SERIAL
  if (verbose_logging) wait_for_serial();
#endif
  Log_info("BL init success");
  return init_time;
}

void initPeripherals(void) {
  hw_config_init(DEVICE_MODEL);
  pins_init();
  buzzer().init();
#ifdef BOARD_TRMNL_X
  touchbar_log_wake_stub_status();
#endif

#if defined(BOARD_SEEED_XIAO_ESP32C3)
  delay(2000);

  if (digitalRead(PIN_INTERRUPT) == LOW) {
    Log_info("Boot button pressed during startup, opening the settings portal...");
    WifiCaptivePortal.requestPortal();
  }
#endif
}

WakeContext readWakeContext(void) {
  wakeup_reason = esp_sleep_get_wakeup_cause();
  bool should_show_error_now =
    (wakeup_reason != ESP_SLEEP_WAKEUP_TIMER); // don't immediately show errors on timer wakeup
  bool gpio_wakeup = (wakeup_reason == ESP_SLEEP_WAKEUP_GPIO || wakeup_reason == ESP_SLEEP_WAKEUP_EXT0 ||
                      wakeup_reason == ESP_SLEEP_WAKEUP_EXT1);
  Log.info("%s [%d]: Wake reason: %d\r\n", __FILE__, __LINE__, (int)wakeup_reason);
  return WakeContext{wakeup_reason, gpio_wakeup, should_show_error_now};
}

// A boot that follows a crash or a brownout runs with the server's feature flags off (FeatureFlags::load).
static bool lastBootCrashed(void) {
  switch (esp_reset_reason()) {
  case ESP_RST_PANIC:
  case ESP_RST_INT_WDT:
  case ESP_RST_TASK_WDT:
  case ESP_RST_WDT:
  case ESP_RST_BROWNOUT:
    return true;
  default:
    return false;
  }
}

void openPreferences(void) {
  Log_info("preferences start");
  bool res = preferences.begin("data", false);
  if (res) {
    Log_info("preferences init success (%d free entries)", preferences.freeEntries());
    featureFlags.load(lastBootCrashed());
  } else {
    Log_fatal("preferences init failed");
    ESP.restart();
  }
  Log_info("preferences end");
}

#ifndef BOARD_TRMNL_X
void startBoardHardware(const WakeContext &wake, uint32_t init_time) {
  bool double_click = false;
  if (wake.gpio) {
    Log_info("GPIO wakeup detected (%d)", wake.reason);
#if defined(BOARD_SEEED_RETERMINAL_E1001) || defined(BOARD_SEEED_RETERMINAL_E1002)
    // Physical button mapping on reTerminal E1001 / E-Series:
    // KEY2 (Left): GPIO 5 -> Previous screen (SF_REWIND)
    // KEY1 (Right): GPIO 4 -> Next screen (advances playlist)
    // KEY0 (Center / Green): GPIO 3 -> Standard button handling (Refresh / Menu / SF)
    uint64_t ext1_pins = esp_sleep_get_ext1_wakeup_status();
    Log_info("ext1 wakeup pin status: 0x%llx", ext1_pins);
    if ((ext1_pins & (1ULL << 5)) != 0 || digitalRead(5) == LOW) {
      Log_info("Left button (GPIO 5) pressed -> Previous screen (SF_REWIND)");
      buzzer().beep(100);
      special_function = SF_REWIND;
      special_function_chosen = true;
    } else if ((ext1_pins & (1ULL << 4)) != 0 || digitalRead(4) == LOW) {
      Log_info("Right button (GPIO 4) pressed -> Next screen");
      buzzer().beep(100);
      // special_function is SF_NONE; normal display check-in advances playlist
    } else {
      ButtonPressResult button = read_button_presses();
      wait_for_serial();
      double_click = button_wake_act(button);
    }
#else
    ButtonPressResult button = read_button_presses();
    wait_for_serial();
    double_click = button_wake_act(button);
#endif
  } else {
    wait_for_serial();
    Log_info("Non-GPIO wakeup (%d) -> didn't read buttons", wake.reason);
  }

  // After the button: the SCD41's sample wait is a light sleep, which overwrites the wakeup cause
  sensor().init(pDevice);

  if (double_click) button_wake_run_special_function();
  // Read the battery voltage BEFORE the display or WiFi is turned on
  battery_voltage = battery().readVoltage(pDevice);

  // EPD init
  // EPD clear
  Log.info("%s [%d]: Display init\r\n", __FILE__, __LINE__);
  display_init();

  // Mount SPIFFS
  filesystem_init();
}
#else // BOARD_TRMNL_X
void startBoardHardware(const WakeContext &wake, uint32_t init_time) {
  Log.info("%s [%d]: Display init\r\n", __FILE__, __LINE__);
  iqs323_task_i2c_lock();
  display_init();
  otg_turn_off(); // Since OTG function was commented out, need to ensure that OTG is turned off
  iqs323_task_i2c_unlock();
  filesystem_init();

  Wire.setClock(100000);

  // After the button: the SCD41's sample wait is a light sleep, which overwrites the wakeup cause
  sensor().init(pDevice);

  touchbar_start(wake.reason, wake.gpio);

  Log_info("init time: %ld us", init_time);

  // Read the gauge before the panel draws load current, and before the logo
  // is drawn so its battery icon has a snapshot to read.
  battery_count = detect_battery_count();
  battery_charging = (power().chargingStatus() == ChargingStatus::CHARGING);
  Log_info("BATTERY COUNT: %d", battery_count);
  Log_info("BATTERY CHARGING: %s", battery_charging ? "YES" : "NO");

  battery().gaugeInit();
  battery_voltage = battery().readVoltage(); // Read the battery voltage BEFORE WiFi is turned on
}
#endif // BOARD_TRMNL_X

void logVersions(void) {
  Log_info("Firmware version %s", Messages::firmware_version().c_str());
  Log_info("Arduino version %d.%d.%d", ESP_ARDUINO_VERSION_MAJOR, ESP_ARDUINO_VERSION_MINOR, ESP_ARDUINO_VERSION_PATCH);
  Log_info("ESP-IDF version %d.%d.%d", ESP_IDF_VERSION_MAJOR, ESP_IDF_VERSION_MINOR, ESP_IDF_VERSION_PATCH);
  list_files();
  log_nvs_usage();
}
