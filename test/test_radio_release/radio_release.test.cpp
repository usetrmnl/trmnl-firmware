#include <radio_release.h>
#include <unity.h>

void test_scheduled_transfer_stops_only_once() {
  RadioRelease radios;
  int calls = 0;
  auto stop = [&] {
    TEST_ASSERT_TRUE(radios.closed());
    TEST_ASSERT_EQUAL_INT(0, calls++);
  };
  radios.finish(true, false, false, stop);
  radios.finish(true, false, false, stop);
  radios.finish(true, false, false, stop);
  TEST_ASSERT_EQUAL_INT(1, calls);
}

void test_portal_interactive_and_ota_keep_network() {
  RadioRelease radios;
  int calls = 0;
  auto count = [&] { ++calls; };
  radios.finish(false, false, false, count);
  radios.finish(true, true, false, count);
  radios.finish(true, false, true, count);
  TEST_ASSERT_FALSE(radios.closed());
  TEST_ASSERT_EQUAL_INT(0, calls);
}

void test_interactive_session_can_stop_when_work_finishes() {
  RadioRelease radios;
  bool stopped = false;
  auto stop = [&] { stopped = true; };
  radios.finish(true, true, false, stop);
  TEST_ASSERT_FALSE(stopped);
  radios.finish(true, false, false, stop);
  TEST_ASSERT_TRUE(stopped);
}

void setUp() {}
void tearDown() {}

int main(int, char **) {
  UNITY_BEGIN();
  RUN_TEST(test_scheduled_transfer_stops_only_once);
  RUN_TEST(test_portal_interactive_and_ota_keep_network);
  RUN_TEST(test_interactive_session_can_stop_when_work_finishes);
  return UNITY_END();
}
