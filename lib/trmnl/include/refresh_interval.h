#pragma once

#include <persistence_interface.h>
#include <stdint.h>

#define MAX_QUIET_SLOW_RETRIES         12  // 12 tries * 5 minutes = 1 hour
#define SHORT_TERM_SLOW_RETRY_INTERVAL 300 // 5 minutes
#define LONG_TERM_SLOW_RETRY_INTERVAL  900 // 15 minutes
#define FAILED_UPDATE_RETRY_INTERVAL   30  // seconds the update failure message stays up

// Single owner of the device's stored refresh interval ("refresh_rate" in NVS):
// the number of seconds goToSleep() arms the deep-sleep timer with. Covers the
// server-provided rate, the fast-poll backoff used while waiting for setup or
// content, the API/WiFi retry ladders, and the fixed fallback.
class RefreshInterval {
public:
  static constexpr const char *SLEEP_KEY = "refresh_rate";
  static constexpr const char *STREAK_KEY = "fast_polls";

  explicit RefreshInterval(Persistence &persistence);

  // Stored interval in seconds; returns SHORT_TERM_SLOW_RETRY_INTERVAL (or defaultValue) when unset.
  uint32_t seconds();
  uint32_t seconds(uint32_t defaultValue);

  // The local retry ladder leaves the stored healthy schedule intact.
  void stageServerRate(uint64_t rate);
  void finishLocalRequest(bool acceptRate);
  uint32_t applyLocalRetry(uint8_t attempt);
  uint32_t localSleepSeconds(uint64_t deviceId);

  // Each apply* method stores its interval and returns the seconds stored.

  // Server-provided rate from /api/display.
  uint32_t applyServerRate(uint32_t rate);

  // Fast refresh with 5-second sleeps for quick updates during initial device
  // setup, backing off in case the server never returns a good response.
  uint32_t applyFastPoll();
  void resetFastPollStreak();

  // Retry ladders; attempt is 1-based.
  uint32_t applyApiRetry(uint8_t attempt);  // 5 minutes
  uint32_t applyWifiRetry(uint8_t attempt); // 5 minutes, then 15 minutes from the warning onward
  uint32_t applyDefault();                  // fixed fallback, e.g. /api/setup 404
  uint32_t applyFailedUpdate();             // FAILED_UPDATE_RETRY_INTERVAL

private:
  static uint32_t fastPollSeconds(uint32_t streak);
  bool writeIfChanged(uint32_t value);

  Persistence &persistence;
  uint32_t pendingRate = 0;
  uint32_t localRetry = 0;
};
