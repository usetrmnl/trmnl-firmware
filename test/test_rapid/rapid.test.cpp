#include <rapid.h>
#include <unity.h>

void setUp() {}
void tearDown() {}

static void test_all_transitions() {
  for (int y = 0; y < 2; ++y) {
    for (int before = 0; before < 256; ++before) {
      for (int after = 0; after < 256; ++after) {
        auto planes = Rapid::encode(before, after, y);
        for (int x = 0; x < 8; ++x) {
          int bit = 0x80 >> x;
          bool changed = (before ^ after) & bit;
          bool erase = changed && (after & bit);
          TEST_ASSERT_EQUAL(!erase, bool(planes.first & bit));
          TEST_ASSERT_EQUAL(!changed || (erase && (x + y) % 2 == 0), bool(planes.second & bit));
        }
      }
    }
  }
}

static void test_cleanup_timing() {
  Rapid::Waveform erase(0x80, 0x20);
  Rapid::Waveform neighbor(0x80, 0x08);
  int frames = 0;
  for (int i = 0; i < 7; ++i) {
    const auto &phase = erase.phases[i];
    TEST_ASSERT_EQUAL_HEX8(i ? 0x20 : 0x80, phase.drive);
    TEST_ASSERT_EQUAL_HEX8(i ? 0x08 : 0x80, neighbor.phases[i].drive);
    TEST_ASSERT_EQUAL(1, phase.repeats);
    for (auto count : phase.frames)
      frames += count;
  }
  TEST_ASSERT_EQUAL(70, frames);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_all_transitions);
  RUN_TEST(test_cleanup_timing);
  return UNITY_END();
}
