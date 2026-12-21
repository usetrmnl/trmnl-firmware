#include <memory_persistence.h>
#include <ota_schedule.h>
#include <unity.h>

void test_first_attempt_when_never_tried(void) {
  TEST_ASSERT_TRUE(otaAttemptDue(1700000000UL, 0));
  TEST_ASSERT_TRUE(otaAttemptDue(0, 0));
}

void test_skip_when_clock_not_synced_after_prior_attempt(void) { TEST_ASSERT_FALSE(otaAttemptDue(0, 1700000000UL)); }

void test_skip_before_retry_interval_elapsed(void) {
  const uint32_t lastOta = 1700000000UL;
  TEST_ASSERT_FALSE(otaAttemptDue(lastOta + OTA_RETRY_INTERVAL_SECONDS - 1, lastOta));
}

void test_attempt_when_retry_interval_elapsed(void) {
  const uint32_t lastOta = 1700000000UL;
  TEST_ASSERT_TRUE(otaAttemptDue(lastOta + OTA_RETRY_INTERVAL_SECONDS, lastOta));
}

void test_attempt_well_after_retry_interval(void) {
  const uint32_t lastOta = 1700000000UL;
  TEST_ASSERT_TRUE(otaAttemptDue(lastOta + OTA_RETRY_INTERVAL_SECONDS + 3600, lastOta));
}

void test_unsynced_clock_does_not_underflow_into_due(void) { TEST_ASSERT_FALSE(otaAttemptDue(0, 1)); }

void test_force_due_only_when_the_request_changes(void) {
  TEST_ASSERT_TRUE(otaForceDue(1700000000UL, 0));
  TEST_ASSERT_FALSE(otaForceDue(1700000000UL, 1700000000UL));
  TEST_ASSERT_TRUE(otaForceDue(1700000001UL, 1700000000UL));
  TEST_ASSERT_TRUE(otaForceDue(1600000000UL, 1700000000UL)); // an older one is still a new request
}

void test_no_force_without_a_request(void) {
  TEST_ASSERT_FALSE(otaForceDue(0, 0));
  TEST_ASSERT_FALSE(otaForceDue(0, 1700000000UL));
}

void test_tried_force_request_waits_for_the_clock_when_attempt_time_unknown(void) {
  TEST_ASSERT_FALSE(otaAttemptDue(0, 0, true));
  TEST_ASSERT_TRUE(otaAttemptDue(1700000000UL, 0, true));
}

void test_tried_force_request_is_due_again_after_retry_interval(void) {
  const uint32_t lastOta = 1700000000UL;
  TEST_ASSERT_FALSE(otaAttemptDue(lastOta + OTA_RETRY_INTERVAL_SECONDS - 1, lastOta, true));
  TEST_ASSERT_TRUE(otaAttemptDue(lastOta + OTA_RETRY_INTERVAL_SECONDS, lastOta, true));
}

void test_force_request_is_remembered(void) {
  MemoryPersistence persistence;
  TEST_ASSERT_EQUAL_UINT32(0, otaLastForceRequest(persistence));

  otaRecordForceRequest(persistence, 1700000000UL);
  TEST_ASSERT_EQUAL_UINT32(1700000000UL, otaLastForceRequest(persistence));

  otaRecordForceRequest(persistence, 0); // an answer without one doesn't forget it
  TEST_ASSERT_EQUAL_UINT32(1700000000UL, otaLastForceRequest(persistence));

  otaRecordForceRequest(persistence, 1700000000UL);
  TEST_ASSERT_EQUAL_UINT32(1, persistence.writeCount);
}

void setUp(void) {}
void tearDown(void) {}

void process() {
  UNITY_BEGIN();
  RUN_TEST(test_first_attempt_when_never_tried);
  RUN_TEST(test_skip_when_clock_not_synced_after_prior_attempt);
  RUN_TEST(test_skip_before_retry_interval_elapsed);
  RUN_TEST(test_attempt_when_retry_interval_elapsed);
  RUN_TEST(test_attempt_well_after_retry_interval);
  RUN_TEST(test_unsynced_clock_does_not_underflow_into_due);
  RUN_TEST(test_force_due_only_when_the_request_changes);
  RUN_TEST(test_no_force_without_a_request);
  RUN_TEST(test_tried_force_request_waits_for_the_clock_when_attempt_time_unknown);
  RUN_TEST(test_tried_force_request_is_due_again_after_retry_interval);
  RUN_TEST(test_force_request_is_remembered);
  UNITY_END();
}

int main(int argc, char **argv) {
  (void)argc;
  (void)argv;
  process();
  return 0;
}
