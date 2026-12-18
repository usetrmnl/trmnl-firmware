#include <memory_persistence.h>
#include <refresh_interval.h>
#include <unity.h>

// Devices in the field already store these keys; renaming them would orphan
// the persisted values on upgrade.
void test_nvs_keys_are_stable(void) {
  TEST_ASSERT_EQUAL_STRING("refresh_rate", RefreshInterval::SLEEP_KEY);
  TEST_ASSERT_EQUAL_STRING("fast_polls", RefreshInterval::STREAK_KEY);
}

// Seed the persisted streak so the next poll is the streak-th one, then return
// the sleep applyFastPoll() picks for it.
uint32_t sleepAtStreak(uint32_t streak) {
  MemoryPersistence persistence;
  RefreshInterval refreshInterval(persistence);
  persistence.writeUint(RefreshInterval::STREAK_KEY, streak - 1);
  return refreshInterval.applyFastPoll();
}

void test_ladder_keeps_setup_window_at_five_seconds(void) {
  TEST_ASSERT_EQUAL_UINT32(5, sleepAtStreak(1));
  TEST_ASSERT_EQUAL_UINT32(5, sleepAtStreak(50));
}

void test_ladder_backs_off_past_the_setup_window(void) {
  TEST_ASSERT_EQUAL_UINT32(60, sleepAtStreak(51));
  TEST_ASSERT_EQUAL_UINT32(60, sleepAtStreak(60));
  TEST_ASSERT_EQUAL_UINT32(900, sleepAtStreak(61));
  TEST_ASSERT_EQUAL_UINT32(900, sleepAtStreak(70));
}

void test_ladder_caps_at_one_hour(void) {
  TEST_ASSERT_EQUAL_UINT32(3600, sleepAtStreak(71));
  TEST_ASSERT_EQUAL_UINT32(3600, sleepAtStreak(1000000));
}

void test_fast_poll_advances_the_streak_and_stores_the_interval(void) {
  MemoryPersistence persistence;
  RefreshInterval refreshInterval(persistence);
  TEST_ASSERT_EQUAL_UINT32(5, refreshInterval.applyFastPoll());
  TEST_ASSERT_EQUAL_UINT32(1, persistence.readUint(RefreshInterval::STREAK_KEY, 0));
  TEST_ASSERT_EQUAL_UINT32(5, persistence.readUint(RefreshInterval::SLEEP_KEY, 0));
  for (int i = 0; i < 50; i++)
    refreshInterval.applyFastPoll();
  TEST_ASSERT_EQUAL_UINT32(60, refreshInterval.applyFastPoll());
  TEST_ASSERT_EQUAL_UINT32(60, refreshInterval.seconds());
}

void test_reset_returns_the_ladder_to_five_seconds(void) {
  MemoryPersistence persistence;
  RefreshInterval refreshInterval(persistence);
  for (int i = 0; i < 100; i++)
    refreshInterval.applyFastPoll();
  refreshInterval.resetFastPollStreak();
  TEST_ASSERT_EQUAL_UINT32(0, persistence.readUint(RefreshInterval::STREAK_KEY, 0));
  TEST_ASSERT_EQUAL_UINT32(5, refreshInterval.applyFastPoll());
}

// A device stuck on a never-resolving "keep polling" response (abandoned setup,
// empty playlist) wakes ~6,600x/day on a flat 5s sleep; ~8s awake overhead per
// wake (boot + WiFi + TLS) matches the ~13s cadence observed on OG hardware.
void test_daily_wake_budget_is_bounded(void) {
  const uint32_t awake_overhead_s = 8;
  const uint32_t day_s = 24 * 3600;

  uint32_t wakes_flat = 0;
  for (uint32_t t = 0; t < day_s; t += awake_overhead_s + 5)
    wakes_flat++;

  MemoryPersistence persistence;
  RefreshInterval refreshInterval(persistence);
  uint32_t wakes_ladder = 0;
  for (uint32_t t = 0; t < day_s; t += awake_overhead_s + refreshInterval.applyFastPoll())
    wakes_ladder++;

  TEST_ASSERT_GREATER_THAN_UINT32(6000, wakes_flat);
  TEST_ASSERT_LESS_THAN_UINT32(120, wakes_ladder);
}

void test_server_rate_is_stored(void) {
  MemoryPersistence persistence;
  RefreshInterval refreshInterval(persistence);
  TEST_ASSERT_EQUAL_UINT32(300, refreshInterval.applyServerRate(300));
  TEST_ASSERT_EQUAL_UINT32(300, refreshInterval.seconds());
}

void test_server_rate_skips_the_write_when_unchanged(void) {
  MemoryPersistence persistence;
  RefreshInterval refreshInterval(persistence);
  refreshInterval.applyServerRate(300);
  uint32_t writes = persistence.writeCount;
  TEST_ASSERT_EQUAL_UINT32(300, refreshInterval.applyServerRate(300));
  TEST_ASSERT_EQUAL_UINT32(writes, persistence.writeCount);
}

void test_server_rate_writes_when_key_is_absent_even_at_the_default(void) {
  MemoryPersistence persistence;
  RefreshInterval refreshInterval(persistence);
  refreshInterval.applyServerRate(SHORT_TERM_SLOW_RETRY_INTERVAL);
  TEST_ASSERT_TRUE(persistence.recordExists(RefreshInterval::SLEEP_KEY));
}

// API failures retry on a flat 5 minute interval regardless of attempt number.
void test_api_retry_is_flat_five_minutes(void) {
  MemoryPersistence persistence;
  RefreshInterval refreshInterval(persistence);
  TEST_ASSERT_EQUAL_UINT32(SHORT_TERM_SLOW_RETRY_INTERVAL, refreshInterval.applyApiRetry(1));
  TEST_ASSERT_EQUAL_UINT32(SHORT_TERM_SLOW_RETRY_INTERVAL, refreshInterval.applyApiRetry(4));
  TEST_ASSERT_EQUAL_UINT32(SHORT_TERM_SLOW_RETRY_INTERVAL, refreshInterval.applyApiRetry(100));
  TEST_ASSERT_EQUAL_UINT32(SHORT_TERM_SLOW_RETRY_INTERVAL, refreshInterval.seconds());
}

// Wi-Fi failures retry every 5 minutes for about an hour, then back off to 15 minutes.
void test_wifi_retry_backs_off_after_quiet_retries(void) {
  MemoryPersistence persistence;
  RefreshInterval refreshInterval(persistence);
  TEST_ASSERT_EQUAL_UINT32(SHORT_TERM_SLOW_RETRY_INTERVAL, refreshInterval.applyWifiRetry(1));
  TEST_ASSERT_EQUAL_UINT32(SHORT_TERM_SLOW_RETRY_INTERVAL, refreshInterval.applyWifiRetry(MAX_QUIET_SLOW_RETRIES - 1));
  TEST_ASSERT_EQUAL_UINT32(LONG_TERM_SLOW_RETRY_INTERVAL, refreshInterval.applyWifiRetry(MAX_QUIET_SLOW_RETRIES));
  TEST_ASSERT_EQUAL_UINT32(LONG_TERM_SLOW_RETRY_INTERVAL, refreshInterval.applyWifiRetry(MAX_QUIET_SLOW_RETRIES + 5));
  TEST_ASSERT_EQUAL_UINT32(LONG_TERM_SLOW_RETRY_INTERVAL, refreshInterval.seconds());
}

void test_default_fallback_is_five_minutes(void) {
  MemoryPersistence persistence;
  RefreshInterval refreshInterval(persistence);
  TEST_ASSERT_EQUAL_UINT32(SHORT_TERM_SLOW_RETRY_INTERVAL, refreshInterval.applyDefault());
  TEST_ASSERT_EQUAL_UINT32(SHORT_TERM_SLOW_RETRY_INTERVAL, refreshInterval.seconds());
}

void test_local_retry_ladder_and_jitter_are_bounded(void) {
  MemoryPersistence persistence;
  RefreshInterval interval(persistence);
  interval.applyServerRate(90);
  const uint32_t writes = persistence.writeCount;
  const uint32_t expected[] = {300, 600, 1200, 1200, 1200, 1200};
  for (uint8_t attempt = 1; attempt <= 6; ++attempt) {
    const uint32_t base = expected[attempt - 1];
    TEST_ASSERT_EQUAL_UINT32(base, interval.applyLocalRetry(attempt));
    TEST_ASSERT_EQUAL_UINT32(base, interval.localSleepSeconds(0));
    for (uint64_t device = 0; device < 128; ++device) {
      const uint32_t sleep = interval.localSleepSeconds(device);
      TEST_ASSERT_TRUE(sleep >= base - 30 && sleep <= base + 30 && sleep <= 1200);
      if (attempt == 1) TEST_ASSERT_EQUAL_UINT32(300, sleep);
    }
  }
  TEST_ASSERT_EQUAL_UINT32(1200, interval.applyLocalRetry(UINT8_MAX));
  TEST_ASSERT_EQUAL_UINT32(1170, interval.localSleepSeconds(30));
  TEST_ASSERT_EQUAL_UINT32(1199, interval.localSleepSeconds(32));
  TEST_ASSERT_EQUAL_UINT32(writes, persistence.writeCount);
  TEST_ASSERT_EQUAL_UINT32(90, interval.seconds());
  RefreshInterval nextWake(persistence);
  TEST_ASSERT_EQUAL_UINT32(90, nextWake.localSleepSeconds(30));
}

void test_failed_images_never_replace_a_working_schedule(void) {
  MemoryPersistence persistence;
  RefreshInterval interval(persistence);
  interval.applyServerRate(60);
  const uint32_t writes = persistence.writeCount;
  for (int failure = 0; failure < 512; ++failure) {
    interval.stageServerRate(failure % 2 ? 10 : 120);
    interval.finishLocalRequest(false);
    interval.applyLocalRetry(6);
    TEST_ASSERT_EQUAL_UINT32(60, interval.seconds());
    TEST_ASSERT_EQUAL_UINT32(1200, interval.localSleepSeconds(0));
  }
  TEST_ASSERT_EQUAL_UINT32(writes, persistence.writeCount);
  interval.stageServerRate(0);
  interval.stageServerRate((1ULL << 32) + 1);
  interval.finishLocalRequest(true);
  TEST_ASSERT_EQUAL_UINT32(60, interval.localSleepSeconds(30));
  interval.stageServerRate(900);
  interval.finishLocalRequest(true);
  TEST_ASSERT_EQUAL_UINT32(900, interval.localSleepSeconds(30));
  TEST_ASSERT_EQUAL_UINT32(writes + 1, persistence.writeCount);
}

void test_local_fast_poll_and_server_schedule_never_get_jitter(void) {
  MemoryPersistence persistence;
  RefreshInterval interval(persistence);
  interval.applyLocalRetry(4);
  persistence.writeUint(RefreshInterval::STREAK_KEY, 60);
  interval.applyFastPoll();
  TEST_ASSERT_EQUAL_UINT32(900, interval.localSleepSeconds(30));
  interval.applyServerRate(1800);
  TEST_ASSERT_EQUAL_UINT32(1800, interval.localSleepSeconds(30));
}

void test_seconds_defaults(void) {
  MemoryPersistence persistence;
  RefreshInterval refreshInterval(persistence);
  TEST_ASSERT_EQUAL_UINT32(SHORT_TERM_SLOW_RETRY_INTERVAL, refreshInterval.seconds());
  TEST_ASSERT_EQUAL_UINT32(0, refreshInterval.seconds(0)); // telemetry contract
  refreshInterval.applyServerRate(120);
  TEST_ASSERT_EQUAL_UINT32(120, refreshInterval.seconds());
  TEST_ASSERT_EQUAL_UINT32(120, refreshInterval.seconds(0));
}

void setUp(void) {}
void tearDown(void) {}

void process() {
  UNITY_BEGIN();
  RUN_TEST(test_nvs_keys_are_stable);
  RUN_TEST(test_ladder_keeps_setup_window_at_five_seconds);
  RUN_TEST(test_ladder_backs_off_past_the_setup_window);
  RUN_TEST(test_ladder_caps_at_one_hour);
  RUN_TEST(test_fast_poll_advances_the_streak_and_stores_the_interval);
  RUN_TEST(test_reset_returns_the_ladder_to_five_seconds);
  RUN_TEST(test_daily_wake_budget_is_bounded);
  RUN_TEST(test_server_rate_is_stored);
  RUN_TEST(test_server_rate_skips_the_write_when_unchanged);
  RUN_TEST(test_server_rate_writes_when_key_is_absent_even_at_the_default);
  RUN_TEST(test_api_retry_is_flat_five_minutes);
  RUN_TEST(test_wifi_retry_backs_off_after_quiet_retries);
  RUN_TEST(test_default_fallback_is_five_minutes);
  RUN_TEST(test_seconds_defaults);
  RUN_TEST(test_local_retry_ladder_and_jitter_are_bounded);
  RUN_TEST(test_failed_images_never_replace_a_working_schedule);
  RUN_TEST(test_local_fast_poll_and_server_schedule_never_get_jitter);
  UNITY_END();
}

int main(int argc, char **argv) {
  process();
  return 0;
}
