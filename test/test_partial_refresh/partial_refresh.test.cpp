#include <initializer_list>
#include <partial_refresh.h>
#include <unity.h>
#include <vector>

using namespace PartialRefresh;

void setUp() {}
void tearDown() {}

void test_direct_drive_geometry_matches_the_fast_epd_row_loop() {
  TEST_ASSERT_TRUE(supportsGeometry(1872, 1404));
  TEST_ASSERT_TRUE(supportsGeometry(960, 540));
  TEST_ASSERT_TRUE(supportsGeometry(1280, 720));
  TEST_ASSERT_FALSE(supportsGeometry(968, 540));
  TEST_ASSERT_FALSE(supportsGeometry(960, 4097));
  TEST_ASSERT_FALSE(supportsGeometry(0, 540));
  TEST_ASSERT_FALSE(supportsGeometry(960, 0));
}

void test_only_panel_sized_monochrome_pngs_are_eligible() {
  uint8_t png[33] = {137, 'P', 'N', 'G', 13, 10, 26, 10, 0, 0, 0, 13, 'I', 'H', 'D', 'R', 0, 0, 7, 80, 0, 0, 5, 124, 1};
  TEST_ASSERT_TRUE(nativeMono(png, sizeof(png), 1872, 1404));
  TEST_ASSERT_FALSE(nativeMono(png, 32, 1872, 1404));
  TEST_ASSERT_FALSE(nativeMono(nullptr, 33, 1872, 1404));
  TEST_ASSERT_FALSE(nativeMono(png, sizeof(png), 1404, 1872));
  TEST_ASSERT_FALSE(nativeMono(png, sizeof(png), 1871, 1404));
  for (int i : {0, 12, 24, 25, 28}) {
    png[i] ^= 1;
    TEST_ASSERT_FALSE(nativeMono(png, sizeof(png), 1872, 1404));
    png[i] ^= 1;
  }
}

void test_small_changes_in_both_directions_and_large_changes() {
  uint8_t before[10] = {};
  uint8_t after[10] = {};
  TEST_ASSERT_TRUE(compare(before, after, sizeof(before), 0) == Action::Skip);
  before[0] = 0xf0;
  after[9] = 0x0f;
  TEST_ASSERT_TRUE(compare(before, after, sizeof(before), 0) == Action::Partial); // exactly 10%
  after[9] = 0x1f;
  TEST_ASSERT_TRUE(compare(before, after, sizeof(before), 0) == Action::Full);
  TEST_ASSERT_TRUE(compare(nullptr, after, sizeof(before), 0) == Action::Full);
  TEST_ASSERT_TRUE(compare(after, after, sizeof(before), 0) == Action::Full);
  TEST_ASSERT_TRUE(compare(before, after, 0, 0) == Action::Full);
  TEST_ASSERT_TRUE(compare(before, after, SIZE_MAX / 8 + 1, 0) == Action::Full);
}

void test_first_wake_overlay_interaction_and_failure_never_restore() {
  History state{};
  TEST_ASSERT_FALSE(state.canRestore(true, true, false));
  state.commit(Action::Full, 42);
  TEST_ASSERT_TRUE(state.canRestore(true, true, false));
  TEST_ASSERT_FALSE(state.canRestore(false, true, false));
  TEST_ASSERT_FALSE(state.canRestore(true, false, false));
  TEST_ASSERT_FALSE(state.canRestore(true, true, true));
  state.valid = false; // no commit when the panel fails
  TEST_ASSERT_FALSE(state.canRestore(true, true, false));
}

void test_clean_on_eighth_change_without_charging_identical_frames() {
  History state{};
  state.commit(Action::Full, 42);
  uint8_t before[10] = {};
  uint8_t after[10] = {1};
  for (int i = 0; i < 7; ++i) {
    const Action action = compare(before, after, sizeof(before), state.partials);
    TEST_ASSERT_TRUE(action == Action::Partial);
    state.commit(action, i);
  }
  TEST_ASSERT_TRUE(compare(before, after, sizeof(before), state.partials) == Action::Clean);
  after[0] = 0;
  const Action same = compare(before, after, sizeof(before), state.partials);
  TEST_ASSERT_TRUE(same == Action::Skip);
  state.commit(same, 93);
  TEST_ASSERT_EQUAL_UINT32(93, state.checksum);
  TEST_ASSERT_EQUAL_UINT8(7, state.partials);
  state.commit(Action::Clean, 94);
  TEST_ASSERT_EQUAL_UINT8(0, state.partials);
}

void test_verified_rejects_invalid_or_aliased_buffers_before_reading() {
  const uint8_t before = 0, after = 1;
  TEST_ASSERT_TRUE(compareVerified(nullptr, &after, 1, 0).action == Action::Clean);
  TEST_ASSERT_TRUE(compareVerified(&before, nullptr, 1, 0).action == Action::Clean);
  TEST_ASSERT_TRUE(compareVerified(&before, &before, 1, 0).action == Action::Clean);
  TEST_ASSERT_TRUE(compareVerified(&before, &after, 0, 0).action == Action::Clean);
  TEST_ASSERT_TRUE(compareVerified(&before, &after, SIZE_MAX / 8 + 1, 0).action == Action::Clean);
}

void test_verified_limits_total_change_and_erasures_separately() {
  uint8_t before[100] = {}, after[100] = {}; // 800 pixels
  before[0] = 0x7f; // seven new black pixels
  const Decision small = compareVerified(before, after, sizeof(before), 0);
  TEST_ASSERT_TRUE(small.action == Action::Partial);
  TEST_ASSERT_EQUAL_UINT32(7, small.changed);
  TEST_ASSERT_EQUAL_UINT32(0, small.erased);
  before[0] = 0xff;
  TEST_ASSERT_TRUE(compareVerified(before, after, sizeof(before), 0).action == Action::Clean); // exactly 1%
  before[0] = 0;
  after[99] = 7;
  TEST_ASSERT_TRUE(compareVerified(before, after, sizeof(before), 0).action == Action::Partial);
  after[99] = 15;
  const Decision erased = compareVerified(before, after, sizeof(before), 0);
  TEST_ASSERT_TRUE(erased.action == Action::Clean); // exactly 0.5%
  TEST_ASSERT_EQUAL_UINT32(4, erased.erased);
  TEST_ASSERT_EQUAL_UINT32(4, erased.changed);
}

void test_verified_clock_edits_clean_on_third_change_and_skip_repeats() {
  History state{};
  state.commit(Action::Clean, 1);
  const size_t bytes = 1872 * 1404 / 8;
  std::vector<uint8_t> before(bytes, 0xff), after(bytes, 0xff);
  for (int i = 0; i < 3; ++i) {
    for (size_t row = 1310; row < 1350; ++row) {
      after[row * 234 + 20] ^= 0x5a;
      after[row * 234 + 23] ^= 0xf0;
    }
    const Decision edit = compareVerified(before.data(), after.data(), bytes, state.partials);
    TEST_ASSERT_TRUE(edit.action == (i < 2 ? Action::Partial : Action::Clean));
    TEST_ASSERT_EQUAL_UINT32(320, edit.changed);
    state.commit(edit.action, i + 2);
    before = after;
    const Decision same = compareVerified(before.data(), after.data(), bytes, state.partials);
    TEST_ASSERT_TRUE(same.action == Action::Skip);
    state.commit(same.action, i + 2);
    TEST_ASSERT_EQUAL_UINT8(i < 2 ? i + 1 : 0, state.partials);
  }
}

void test_verified_replaced_text_and_artwork_need_a_clean_even_below_old_limit() {
  const size_t bytes = 1872 * 1404 / 8;
  std::vector<uint8_t> before(bytes, 0xff), after(bytes, 0xff);
  // A short text block disappears. Total change is below 1%, but erasure exceeds 0.5%.
  for (size_t row = 1000; row < 1100; ++row)
    for (size_t col = 20; col < 60; ++col)
      before[row * 234 + col] = 0x55;
  const Decision text = compareVerified(before.data(), after.data(), bytes, 0);
  TEST_ASSERT_EQUAL_UINT32(16000, text.erased);
  TEST_ASSERT_TRUE(text.action == Action::Clean);
  // Replacing a large illustration changes pixels in both directions.
  for (size_t i = 0; i < bytes; ++i) {
    before[i] = 0x55;
    after[i] = i % 2 ? 0x54 : 0x57;
  }
  const Decision art = compareVerified(before.data(), after.data(), bytes, 0);
  TEST_ASSERT_TRUE(art.action == Action::Clean);
  TEST_ASSERT_EQUAL_UINT32(bytes, art.changed);
  TEST_ASSERT_EQUAL_UINT32(bytes / 2, art.erased);
  TEST_ASSERT_TRUE(compare(before.data(), after.data(), bytes, 0) == Action::Full);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_direct_drive_geometry_matches_the_fast_epd_row_loop);
  RUN_TEST(test_only_panel_sized_monochrome_pngs_are_eligible);
  RUN_TEST(test_small_changes_in_both_directions_and_large_changes);
  RUN_TEST(test_first_wake_overlay_interaction_and_failure_never_restore);
  RUN_TEST(test_clean_on_eighth_change_without_charging_identical_frames);
  RUN_TEST(test_verified_rejects_invalid_or_aliased_buffers_before_reading);
  RUN_TEST(test_verified_limits_total_change_and_erasures_separately);
  RUN_TEST(test_verified_clock_edits_clean_on_third_change_and_skip_repeats);
  RUN_TEST(test_verified_replaced_text_and_artwork_need_a_clean_even_below_old_limit);
  return UNITY_END();
}
