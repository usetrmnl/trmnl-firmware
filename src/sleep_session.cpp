#include <Arduino.h>
#include <ArduinoLog.h>
#include <WiFi.h>
#include <Wire.h>
#include <app_logger.h>
#include <bl.h>
#include <board_config.h>
#include <config.h>
#include <display.h>
#include <filesystem.h>
#include <globals.h>
#include <misc/clock.h>
#include <pins.h>
#include <refresh_interval.h>
#include <sleep_duration.h>
#include <sleep_session.h>
#include <status_screens.h>
#include <trmnl_log.h>

#include "driver/gpio.h"
#include "esp_system.h"
#include "esp_timer.h"

#ifdef BOARD_TRMNL_X
#include <iqs323_task.h>
#include <touchbar_gesture.h>
#ifdef TRMNL_LOCAL_SERVER
#include <timer_wake_budget.h>
#endif

#include "esp_rtc_time.h"
#include "rtc_wake_stub_trmnl_x.h"
#endif
void frameDeepSleep();

#define AWAKE_TIME_LIMIT_MS (20 * 60 * 1000) // longer than the 15 minute Wi-Fi portal

#ifdef BOARD_TRMNL_X
#define KEPT_TIMER_MIN_SLEEP_US (1 * SLEEP_uS_TO_S_FACTOR) // if due while preparing for sleep

// RTC time of the last sleep's timer, 0 if none
RTC_DATA_ATTR static uint64_t next_timer_wake_rtc_us = 0;
// Preserved across ignored touch wakes. An ordinary reset starts a new measurement.
RTC_DATA_ATTR static uint64_t last_sleep_rtc_us = 0;

// The blocked task may own the logger, filesystem, network or I2C bus. Do not
// run their shutdown paths here. The next timed boot reinitializes peripherals.
[[noreturn]] static void timerOnlyRecovery() {
  constexpr uint64_t retry_us = (uint64_t)SHORT_TERM_SLOW_RETRY_INTERVAL * SLEEP_uS_TO_S_FACTOR;
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  esp_set_deep_sleep_wake_stub(esp_default_wake_deep_sleep);
  if (esp_sleep_enable_timer_wakeup(retry_us) == ESP_OK) {
    last_sleep_rtc_us = esp_rtc_get_time_us();
    next_timer_wake_rtc_us = last_sleep_rtc_us + retry_us;
    esp_deep_sleep_start();
  }
  // Never enter an unwakeable sleep or a tight reset loop.
  vTaskDelay(pdMS_TO_TICKS(30000));
  esp_restart();
}

#ifdef TRMNL_LOCAL_SERVER
static TimerWakeBudget wakeBudget;

static void watchTimerWake(void *) {
  // Allow a slow join, image transfer and a 60 s panel power timeout. A separate
  // task still runs if the main task is waiting on I/O or the timer service.
  vTaskDelay(pdMS_TO_TICKS(150000));
  if (wakeBudget.expire()) timerOnlyRecovery();
  vTaskDelete(nullptr);
}

void startTimerWakeBudget() {
  if (!wakeBudget.start(esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER)) return;
  if (xTaskCreate(watchTimerWake, "wake_budget", 4096, nullptr, 5, nullptr) != pdPASS) timerOnlyRecovery();
}

void cancelTimerWakeBudget() {
  // If timeout won, do not let the main task start a flash update or overwrite
  // the recovery timer while the other core is entering deep sleep.
  if (!wakeBudget.cancel()) {
    for (;;)
      vTaskDelay(portMAX_DELAY);
  }
}

[[noreturn]] void sleepAfterStorageFailure() {
  cancelTimerWakeBudget();
  timerOnlyRecovery();
}
#endif

void stopTouchbarTask(void) {
  if (iqs323_task_deinit()) return;
#ifdef TRMNL_LOCAL_SERVER
  cancelTimerWakeBudget();
#endif
  timerOnlyRecovery();
}
#endif

// The refresh interval, or (keep_timer) the time left on the last sleep's timer
static uint64_t timerSleepUs([[maybe_unused]] bool keep_timer) {
  uint64_t sleep_us = (uint64_t)refreshInterval.seconds() * SLEEP_uS_TO_S_FACTOR;
#ifdef BOARD_TRMNL_X
  const uint64_t now = esp_rtc_get_time_us();
  if (keep_timer && next_timer_wake_rtc_us != 0) {
    const uint64_t remaining = next_timer_wake_rtc_us > now ? next_timer_wake_rtc_us - now : 0;
    // Preserve the original deadline only when it is within the supported sleep interval.
    if (remaining <= (uint64_t)RefreshInterval::MAX_SERVER_SECONDS * SLEEP_uS_TO_S_FACTOR)
      sleep_us = max(remaining, (uint64_t)KEPT_TIMER_MIN_SLEEP_US);
  }
#endif
  return sleep_us;
}

/**
 * @brief Function to sleep preparing and go to sleep
 * @param keep_timer sleep until the last sleep's timer, not for the refresh interval
 * @return none
 */
static void enterSleep(bool keep_timer) {
  Log.info("%s [%d]: go to sleep\r\n", __FILE__, __LINE__);
  submitStoredLogs();

// DEBUG - workaround to prevent crash in the WiFi stack of unknown origin
#ifndef PARALLEL_EPD
  if (WiFi.status() == WL_CONNECTED) {
    WiFi.disconnect();
  }
  WiFi.mode(WIFI_OFF);
#endif

#ifdef WAVESHARE_PHOTOPAINTER
  Wire.begin(47, 48);
  Wire.beginTransmission(0x34); // AXP2101
  Wire.write(0x90); // LDOS ON/OFF control
  Wire.write(0); // all LDOs off
  Wire.write(0);
  Wire.endTransmission();
#endif // WAVESHARE_PHOTOPAINTER

#if BOARD_TRMNL_X
  // A failed task, failed event-mode setup or asserted RDY line must not wake us
  // immediately. The next timed boot will attempt a fresh controller initialization.
  bool touch_wake = iqs323_task_is_ready() && iqs323_task_prepare_sleep(5000) && touchbar_prepare_for_sleep();
  stopTouchbarTask();
  display_sleep();
  config_tca95535_pins_for_lp();
  config_gpio_for_lp();
#endif

  filesystem_deinit();
  const uint64_t requested_us = timerSleepUs(keep_timer);
  uint32_t time_to_sleep = requested_us / SLEEP_uS_TO_S_FACTOR;
  iPrevWakeTime = millis() - startup_time; // save for statistics
  Log.info("%s [%d]: total awake time - %d ms\r\n", __FILE__, __LINE__, iPrevWakeTime);
  Log.info("%s [%d]: time to sleep - %d\r\n", __FILE__, __LINE__, time_to_sleep);
#ifndef BOARD_TRMNL_X
  if (!keep_timer) preferences.putUInt(PREFERENCES_LAST_SLEEP_TIME, systemClock().getTime());
#endif
  preferences.end();
#if defined(BOARD_TRMNL_X) && defined(TRMNL_LOCAL_SERVER)
  cancelTimerWakeBudget();
#endif
  const uint64_t sleep_us = armSleepTimer(requested_us, (uint64_t)SHORT_TERM_SLOW_RETRY_INTERVAL * SLEEP_uS_TO_S_FACTOR,
                                          [](uint64_t us) { return esp_sleep_enable_timer_wakeup(us) == ESP_OK; });
  if (!sleep_us) {
    // Deep sleep without a timer could strand an unattended panel permanently.
    Log_error_serial("Unable to arm wake timer, restarting after a delay");
    delay(30000);
    ESP.restart();
    return;
  }
#ifdef BOARD_TRMNL_X
  const uint64_t now = esp_rtc_get_time_us();
  if (!keep_timer) last_sleep_rtc_us = now;
  next_timer_wake_rtc_us = now + sleep_us;
#endif
#ifdef BOARD_TRMNL_FRAME
  frameDeepSleep();
#endif

  // Configure GPIO pin for wakeup
#if CONFIG_IDF_TARGET_ESP32
#define BUTTON_PIN_BITMASK(GPIO) (1ULL << GPIO)  // 2 ^ GPIO_NUMBER in hex
  esp_sleep_enable_ext1_wakeup(BUTTON_PIN_BITMASK(pDevice->interrupt_pin), ESP_EXT1_WAKEUP_ALL_LOW);
#elif defined(CONFIG_IDF_TARGET_ESP32C3) || defined(CONFIG_IDF_TARGET_ESP32C5)
  pinMode(pDevice->interrupt_pin, INPUT); // needed to not immediately wake up
  esp_deep_sleep_enable_gpio_wakeup(1 << pDevice->interrupt_pin, ESP_GPIO_WAKEUP_GPIO_LOW);
#elif defined(CONFIG_IDF_TARGET_ESP32S3)
#ifdef BOARD_TRMNL_X
  if (touch_wake && gpio_get_level((gpio_num_t)PIN_INTERRUPT) != 0 &&
      esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_INTERRUPT, 0) == ESP_OK) {
    esp_set_deep_sleep_wake_stub(*wakeup_stub);
  }
#else
  esp_sleep_enable_ext0_wakeup((gpio_num_t)pDevice->interrupt_pin, 0);
#endif
#else
#error "Unsupported ESP32 target for GPIO wakeup configuration"
#endif
#if defined(BOARD_XTEINK_X4) || defined(BOARD_XTEINK_X3)
// The Xteink X4 has a high current draw in deep sleep (3-4mA), so allow the user to select
// if they want to completely shut down the power and only update with a physical button press
// or have short battery life (5-7 days) in the normal TRMNL wakeup mode
#ifdef X4_WAKE_ON_BUTTON
  pinMode(13, OUTPUT);
  digitalWrite(13, 0); // cut off the battery power
  delay(100); // allow it to settle before going into power-off
#else // Keep the battery power on and allow timed wakeup
  gpio_hold_en(GPIO_NUM_13); // MOSFET enabling the battery power
  gpio_deep_sleep_hold_en(); // Needed to keep the battery power enabled during RTC sleep
#endif
#endif
#ifdef BOARD_ZECTRIX_NOTE4
  digitalWrite(6, LOW); // disable the EPD power
  gpio_hold_en(GPIO_NUM_17); // MOSFET enabling the battery power
  gpio_deep_sleep_hold_en(); // Needed to keep the battery power enabled during RTC sleep
#endif // BOARD_ZECTRIX_NOTE4C

  esp_deep_sleep_start();
}

void goToSleep(void) { enterSleep(false); }

void finishDisplayAndSleep(void) {
#ifndef BOARD_TRMNL_X
  display_sleep();
#endif
  // The X powers down FastEPD once in enterSleep, after the touch worker has released I2C.
  goToSleep();
}

#ifdef BOARD_TRMNL_X
void goToSleepKeepingTimer(void) {
  if (next_timer_wake_rtc_us != 0 && esp_rtc_get_time_us() >= next_timer_wake_rtc_us) {
    Log_info("Sleep timer already due - not sleeping");
    return;
  }
  enterSleep(true);
}
#endif

void updateTimeSinceSleep(void) {
#ifdef BOARD_TRMNL_X
  systemClock().setTimeFromNTP();
  time_since_sleep = rtcSleepDurationSeconds(esp_rtc_get_time_us(), last_sleep_rtc_us);
#else
  if (systemClock().setTimeFromNTP()) {
    const uint32_t last_sleep = preferences.getUInt(PREFERENCES_LAST_SLEEP_TIME, 0);
    time_since_sleep = sleepDurationSeconds(systemClock().getTime(), last_sleep);
  } else {
    time_since_sleep = 0;
    Log.info("%s [%d]: Time wasn't synced.\r\n", __FILE__, __LINE__);
  }

#endif
  Log.info("%s [%d]: Time since last sleep: %d\r\n", __FILE__, __LINE__, time_since_sleep);
}

void goToSleepButtonOnly(void) {
  submitStoredLogs();
  if (WiFi.status() == WL_CONNECTED) {
    WiFi.disconnect();
  }
  WiFi.mode(WIFI_OFF);
  filesystem_deinit();
  preferences.end();
#if CONFIG_IDF_TARGET_ESP32
#define BUTTON_PIN_BITMASK_BTN(GPIO) (1ULL << GPIO)
  esp_sleep_enable_ext1_wakeup(BUTTON_PIN_BITMASK_BTN(pDevice->interrupt_pin), ESP_EXT1_WAKEUP_ALL_LOW);
#elif defined(CONFIG_IDF_TARGET_ESP32C3) || defined(CONFIG_IDF_TARGET_ESP32C5)
  esp_deep_sleep_enable_gpio_wakeup(1 << pDevice->interrupt_pin, ESP_GPIO_WAKEUP_GPIO_LOW);
#elif CONFIG_IDF_TARGET_ESP32S3
#ifdef BOARD_TRMNL_X
  esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_INTERRUPT, 0);
#else
  esp_sleep_enable_ext0_wakeup((gpio_num_t)pDevice->interrupt_pin, 0);
#endif
#else
#error "Unsupported ESP32 target for GPIO wakeup configuration"
#endif
#ifdef BOARD_XTEINK_X4
  gpio_hold_en(GPIO_NUM_13);
  gpio_deep_sleep_hold_en();
#endif
  esp_deep_sleep_start();
}

void config_gpio_for_lp() {

#ifdef BOARD_TRMNL_X
  // XCL
  pinMode(GPIO_NUM_4, INPUT);

  // Data pins (d8 to d15)
  pinMode(GPIO_NUM_5, INPUT);
  pinMode(GPIO_NUM_6, INPUT);
  pinMode(GPIO_NUM_7, INPUT);
  pinMode(GPIO_NUM_15, INPUT);
  pinMode(GPIO_NUM_16, INPUT);
  pinMode(GPIO_NUM_17, INPUT);
  pinMode(GPIO_NUM_18, INPUT);
  pinMode(GPIO_NUM_8, INPUT);

  // D+ D-
  // pinMode(GPIO_NUM_19, INPUT);
  // pinMode(GPIO_NUM_20, INPUT);

  // Data pins (d0 to d7)
  pinMode(GPIO_NUM_9, INPUT);
  pinMode(GPIO_NUM_10, INPUT);
  pinMode(GPIO_NUM_11, INPUT);
  pinMode(GPIO_NUM_12, INPUT);
  pinMode(GPIO_NUM_13, INPUT);
  pinMode(GPIO_NUM_14, INPUT);
  pinMode(GPIO_NUM_21, INPUT);
  pinMode(GPIO_NUM_47, INPUT);

  // EP_STV
  pinMode(GPIO_NUM_48, INPUT);

  // CKV
  pinMode(GPIO_NUM_45, INPUT);

  // BTN1
  pinMode(GPIO_NUM_0, INPUT);

  // I2C
  pinMode(GPIO_NUM_39, INPUT); // SDA
  pinMode(GPIO_NUM_40, INPUT); // SCL

  // XSTL
  pinMode(GPIO_NUM_41, INPUT);

  // LEH
  pinMode(GPIO_NUM_42, INPUT);

  // UART0
  pinMode(GPIO_NUM_43, INPUT); // TXD
  pinMode(GPIO_NUM_44, INPUT); // RXD
  pinMode(GPIO_NUM_1, INPUT); // CTS
  pinMode(GPIO_NUM_2, INPUT); // RTS
#endif // BOARD_TRMNL_X
} /* config_gpio_for_lp() */

void wifiErrorDeepSleep(void) {
  if (!preferences.isKey(PREFERENCES_CONNECT_WIFI_RETRY_COUNT)) {
    preferences.putInt(PREFERENCES_CONNECT_WIFI_RETRY_COUNT, 1);
  }

  uint8_t retry_count = preferences.getInt(PREFERENCES_CONNECT_WIFI_RETRY_COUNT);

  Log_info("WIFI connection failed! Retry count: %d \n", retry_count);

  refreshInterval.applyWifiRetry(retry_count);

  if (retry_count >= MAX_QUIET_SLOW_RETRIES) {
    preferences.putInt(PREFERENCES_CONNECT_WIFI_RETRY_COUNT, 1);
    showMessageWithLogo(WIFI_FAILED);
    finishDisplayAndSleep();
    return;
  }
  retry_count++;
  preferences.putInt(PREFERENCES_CONNECT_WIFI_RETRY_COUNT, retry_count);

  finishDisplayAndSleep();
}

// A panic reset, so the next boot can report it.
static void awake_time_limit_reached(void *arg) { esp_system_abort("Awake time limit reached"); }

void awake_time_limit_start(void) {
  esp_timer_handle_t timer;
  esp_timer_create_args_t timerArgs = {};

  timerArgs.callback = awake_time_limit_reached;
  timerArgs.name = "awake_limit";
  if (esp_timer_create(&timerArgs, &timer) == ESP_OK) {
    esp_timer_start_once(timer, (uint64_t)AWAKE_TIME_LIMIT_MS * 1000);
  } else {
    Log_error("Awake time limit timer not created");
  }
}
