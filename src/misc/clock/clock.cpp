#include <Arduino.h>
#include <ArduinoLog.h>
#include <misc/clock.h>
#include <ntp_policy.h>

#ifdef TRMNL_LOCAL_SERVER
#include <config.h>
#endif

#if defined(TRMNL_LOCAL_SERVER) && __has_include("esp_rtc_time.h")
#define TRMNL_HAS_RTC_COOLDOWN
#include "esp_rtc_time.h"

RTC_DATA_ATTR static uint64_t last_ntp_failure_us = 0;
#endif

#include "esp_sntp.h"

#define CLOCK_SNTP_TIMEOUT_MS 10000
#define CLOCK_SNTP_POLL_MS    50

uint32_t Clock::getTime() {
  time_t now;
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 200)) {
    Log.info("%s [%d]: Failed to obtain time. \r\n", __FILE__, __LINE__);
    return (0);
  }
  time(&now);
  return now;
}

// Not sure if WiFiClientSecure checks the validity date of the certificate.
// Setting clock just to be sure...
bool Clock::setTimeFromNTP() {
  Preferences prefs;
  prefs.begin("data");
  bool localHttp = false;
#ifdef TRMNL_LOCAL_SERVER
  localHttp = prefs.getString(PREFERENCES_API_URL, API_BASE_URL).startsWith("http://");
#endif
#ifdef TRMNL_HAS_RTC_COOLDOWN
  if (localHttp && NtpPolicy::coolingDown(esp_rtc_get_time_us(), last_ntp_failure_us)) {
    prefs.end();
    return false;
  }
#endif
  const uint32_t lastSync = prefs.getUInt("last_sync", 0);
  const uint32_t now = lastSync ? getTime() : 0;
  if (lastSync && now >= lastSync && now - lastSync < 24 * 60 * 60) {
    prefs.end();
    return true;
  }

  String ntp = prefs.getString("ntp_server", "");
  ntp.trim();
  if (ntp.isEmpty()) ntp = "time.google.com";
  Log.info("%s [%d]: Using NTP: %s\r\n", __FILE__, __LINE__, ntp.c_str());
  bool sync_status = sync(prefs, ntp, localHttp);
#ifdef TRMNL_HAS_RTC_COOLDOWN
  last_ntp_failure_us = localHttp && !sync_status ? esp_rtc_get_time_us() : 0;
#endif
  prefs.end();
  return sync_status;
}

bool Clock::sync(Preferences &prefs, const String &ntpServer, bool localHttp) {
  bool sync_status = false;
  struct tm timeinfo = {};
  esp_sntp_set_sync_status(SNTP_SYNC_STATUS_RESET);

  // SNTP keeps the pointer it is given and resolves the name again on every retry, after this
  // function (and the caller's String) is gone: hand it storage that stays.
  static char server[256];
  strlcpy(server, ntpServer.c_str(), sizeof(server));
  configTime(0, 0, server, localHttp ? nullptr : "pool.ntp.org");

  for (int i = 0; i < SNTP_MAX_SERVERS; i++) {
    const char *srv = esp_sntp_getservername(i);
    if (srv && strlen(srv) > 0) {
      Log.info("%s [%d]: SNTP server[%d]: %s\r\n", __FILE__, __LINE__, i, srv);
    }
  }

  Log.info("%s [%d]: Time sync started\r\n", __FILE__, __LINE__);

  // Wait for an actual SNTP response. getLocalTime() alone only checks that the clock holds a
  // plausible year, which the RTC already does after deep sleep, so it reports success whether
  // or not NTP answered.
  bool synced = false;
  const uint32_t start_ms = millis();
  const uint32_t timeout = localHttp ? NtpPolicy::LOCAL_WAIT_MS : CLOCK_SNTP_TIMEOUT_MS;
  while (millis() - start_ms < timeout) {
    if (esp_sntp_get_sync_status() == SNTP_SYNC_STATUS_COMPLETED) {
      synced = true;
      break;
    }
    delay(CLOCK_SNTP_POLL_MS);
  }

  if (synced && getLocalTime(&timeinfo)) {
    sync_status = true;
    Log.info("%s [%d]: Time sync succeeded in %d ms\r\n", __FILE__, __LINE__, (int)(millis() - start_ms));
    prefs.putUInt("last_sync", getTime()); // save epoch time of last sync
  } else {
    Log.info("%s [%d]: Time sync failed after %d ms\r\n", __FILE__, __LINE__, (int)(millis() - start_ms));
  }

  time_t now = time(nullptr);
  Log.info("%s [%d]: Current time - %s\r\n", __FILE__, __LINE__, ctime(&now));

  return sync_status;
}

#if defined(INCLUDE_CLOCK_X)
static ClockX clockInstance;
#else
static Clock clockInstance;
#endif

Clock &systemClock() { return clockInstance; }
