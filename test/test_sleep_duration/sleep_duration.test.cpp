#include <sleep_duration.h>
#include <timer_wake_budget.h>
#include <unity.h>

void test_elapsed_sleep_duration() { TEST_ASSERT_EQUAL_UINT32(900, sleepDurationSeconds(1700000900UL, 1700000000UL)); }

void test_no_previous_sleep() { TEST_ASSERT_EQUAL_UINT32(0, sleepDurationSeconds(1700000000UL, 0)); }

void test_unavailable_clock() { TEST_ASSERT_EQUAL_UINT32(0, sleepDurationSeconds(0, 1700000000UL)); }

void test_clock_moved_backwards() { TEST_ASSERT_EQUAL_UINT32(0, sleepDurationSeconds(1700000000UL, 1700000900UL)); }

void test_equal_timestamps() { TEST_ASSERT_EQUAL_UINT32(0, sleepDurationSeconds(1700000000UL, 1700000000UL)); }

void test_future_saved_timestamp() { TEST_ASSERT_EQUAL_UINT32(0, sleepDurationSeconds(1700000000UL, UINT32_MAX)); }

void test_large_valid_duration() { TEST_ASSERT_EQUAL_UINT32(UINT32_MAX - 1, sleepDurationSeconds(UINT32_MAX, 1)); }

void test_rtc_duration_survives_long_uptime_and_rejects_reset() {
  const uint64_t start = 1234567890123ULL;
  TEST_ASSERT_EQUAL_UINT32(61, rtcSleepDurationSeconds(start + 61999999, start));
  TEST_ASSERT_EQUAL_UINT32(0, rtcSleepDurationSeconds(start - 1, start));
  TEST_ASSERT_EQUAL_UINT32(0, rtcSleepDurationSeconds(start, 0));
}

void test_timer_records_interval_actually_armed() {
  unsigned calls = 0;
  auto arm = [&](uint64_t us) {
    ++calls;
    return us == 60000000 || us == 300000000;
  };
  TEST_ASSERT_EQUAL_UINT64(60000000, armSleepTimer(60000000, 300000000, arm));
  TEST_ASSERT_EQUAL_UINT64(300000000, armSleepTimer(0, 300000000, arm));
  TEST_ASSERT_EQUAL_UINT64(300000000, armSleepTimer(UINT64_MAX, 300000000, arm));
  TEST_ASSERT_EQUAL_UINT(4, calls);
  TEST_ASSERT_EQUAL_UINT64(0, armSleepTimer(60000000, 300000000, [](uint64_t) { return false; }));
}

void test_manual_wake_never_claims_timeout() {
  TimerWakeBudget budget;
  TEST_ASSERT_FALSE(budget.start(false));
  TEST_ASSERT_FALSE(budget.expire());
  TEST_ASSERT_TRUE(budget.cancel());
}

void test_timer_handoff_excludes_late_recovery() {
  TimerWakeBudget budget;
  TEST_ASSERT_TRUE(budget.start(true));
  TEST_ASSERT_TRUE(budget.cancel());
  TEST_ASSERT_TRUE(budget.cancel());
  TEST_ASSERT_FALSE(budget.expire());
}

void test_timeout_excludes_late_ota_or_sleep_handoff() {
  TimerWakeBudget budget;
  TEST_ASSERT_TRUE(budget.start(true));
  TEST_ASSERT_TRUE(budget.expire());
  TEST_ASSERT_FALSE(budget.cancel());
  TEST_ASSERT_FALSE(budget.expire());
}

void setUp(void) {}
void tearDown(void) {}

int main(int argc, char **argv) {
  (void)argc;
  (void)argv;
  UNITY_BEGIN();
  RUN_TEST(test_manual_wake_never_claims_timeout);
  RUN_TEST(test_timer_handoff_excludes_late_recovery);
  RUN_TEST(test_timeout_excludes_late_ota_or_sleep_handoff);
  RUN_TEST(test_rtc_duration_survives_long_uptime_and_rejects_reset);
  RUN_TEST(test_timer_records_interval_actually_armed);
  RUN_TEST(test_elapsed_sleep_duration);
  RUN_TEST(test_no_previous_sleep);
  RUN_TEST(test_unavailable_clock);
  RUN_TEST(test_clock_moved_backwards);
  RUN_TEST(test_equal_timestamps);
  RUN_TEST(test_future_saved_timestamp);
  RUN_TEST(test_large_valid_duration);
  return UNITY_END();
}
