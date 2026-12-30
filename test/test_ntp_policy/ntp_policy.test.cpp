#include <ntp_policy.h>
#include <unity.h>

void test_retry_budget_survives_sleep_and_handles_rtc_reset() {
  const uint64_t failed = 56789012345ULL;
  TEST_ASSERT_FALSE(NtpPolicy::coolingDown(failed, 0));
  TEST_ASSERT_TRUE(NtpPolicy::coolingDown(failed, failed));
  TEST_ASSERT_TRUE(NtpPolicy::coolingDown(failed + NtpPolicy::RETRY_US - 1, failed));
  TEST_ASSERT_FALSE(NtpPolicy::coolingDown(failed + NtpPolicy::RETRY_US, failed));
  TEST_ASSERT_FALSE(NtpPolicy::coolingDown(1, failed));
}

void test_local_modem_uses_only_requested_time_source() {
  TEST_ASSERT_EQUAL_STRING("AT+CIPSNTPCFG=1,0,\"clock.example\"",
                           NtpPolicy::modemCommand("clock.example", true).c_str());
  TEST_ASSERT_EQUAL_STRING("AT+CIPSNTPCFG=1,0,\"time.google.com\",\"time.cloudflare.com\"",
                           NtpPolicy::modemCommand("time.google.com", false).c_str());
}

void test_invalid_time_source_does_not_reach_uart() {
  TEST_ASSERT_TRUE(NtpPolicy::modemCommand("", true).length() == 0);
  TEST_ASSERT_TRUE(NtpPolicy::modemCommand("clock\r\n", true).length() == 0);
}

void setUp() {}
void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_retry_budget_survives_sleep_and_handles_rtc_reset);
  RUN_TEST(test_local_modem_uses_only_requested_time_source);
  RUN_TEST(test_invalid_time_source_does_not_reach_uart);
  return UNITY_END();
}
