#include <memory_persistence.h>
#include <unity.h>
#include <wake_step.h>

void test_a_wake_that_reached_sleep_leaves_nothing(void) {
  MemoryPersistence persistence;

  wakeStepRecord(persistence, WakeStep::PanelDraw);
  wakeStepRecord(persistence, WakeStep::None);

  TEST_ASSERT_FALSE(persistence.recordExists(WAKE_STEP_KEY));
  TEST_ASSERT_EQUAL_UINT8((uint8_t)WakeStep::None, (uint8_t)wakeStepTakeUnfinished(persistence));
}

void test_a_draw_and_its_sleep_cost_two_writes(void) {
  MemoryPersistence persistence;

  wakeStepRecord(persistence, WakeStep::PanelDraw);
  wakeStepRecord(persistence, WakeStep::PanelDraw); // a second draw in the same wake
  wakeStepRecord(persistence, WakeStep::None);

  TEST_ASSERT_EQUAL_UINT32(2, persistence.writeCount);
}

void test_a_wake_without_a_draw_writes_nothing(void) {
  MemoryPersistence persistence;

  wakeStepTakeUnfinished(persistence);
  wakeStepRecord(persistence, WakeStep::None);

  TEST_ASSERT_EQUAL_UINT32(0, persistence.writeCount);
}

void test_the_next_boot_takes_the_unfinished_step_once(void) {
  MemoryPersistence persistence;
  wakeStepRecord(persistence, WakeStep::PanelDraw);

  TEST_ASSERT_EQUAL_UINT8((uint8_t)WakeStep::PanelDraw, (uint8_t)wakeStepTakeUnfinished(persistence));
  TEST_ASSERT_EQUAL_UINT8((uint8_t)WakeStep::None, (uint8_t)wakeStepTakeUnfinished(persistence));
  TEST_ASSERT_FALSE(persistence.recordExists(WAKE_STEP_KEY));
}

void test_step_names(void) {
  TEST_ASSERT_EQUAL_STRING("none", wakeStepName(WakeStep::None));
  TEST_ASSERT_EQUAL_STRING("panel draw", wakeStepName(WakeStep::PanelDraw));
  TEST_ASSERT_EQUAL_STRING("unknown", wakeStepName((WakeStep)200));
}

void setUp(void) {}
void tearDown(void) {}

void process() {
  UNITY_BEGIN();
  RUN_TEST(test_a_wake_that_reached_sleep_leaves_nothing);
  RUN_TEST(test_a_draw_and_its_sleep_cost_two_writes);
  RUN_TEST(test_a_wake_without_a_draw_writes_nothing);
  RUN_TEST(test_the_next_boot_takes_the_unfinished_step_once);
  RUN_TEST(test_step_names);
  UNITY_END();
}

int main(int argc, char **argv) {
  process();
  return 0;
}
