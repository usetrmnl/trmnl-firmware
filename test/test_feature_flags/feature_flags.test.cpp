#include <ArduinoJson.h>
#include <feature_flags.h>
#include <memory_persistence.h>
#include <unity.h>

static const uint32_t CANARY = 1u << static_cast<uint8_t>(FeatureFlag::CANARY);

static uint32_t flagsOfJson(const char *json) {
  JsonDocument doc;
  deserializeJson(doc, json);
  return parseFeatureFlags(doc.as<JsonArrayConst>());
}

// Devices in the field store the flags under this key, by these names.
void test_nvs_key_and_names_are_stable(void) {
  TEST_ASSERT_EQUAL_STRING("features", FeatureFlags::KEY);
  TEST_ASSERT_EQUAL_STRING("canary", featureFlagNames(CANARY).c_str());
}

void test_array_names_become_flags(void) { TEST_ASSERT_EQUAL_UINT32(CANARY, flagsOfJson("[\"canary\"]")); }

void test_array_skips_unknown_names_and_other_values(void) {
  TEST_ASSERT_EQUAL_UINT32(CANARY, flagsOfJson("[\"not_a_flag\", 7, null, \"canary\", \"canary2\", \"can\"]"));
  TEST_ASSERT_EQUAL_UINT32(0, flagsOfJson("[\"not_a_flag\"]"));
  TEST_ASSERT_EQUAL_UINT32(0, flagsOfJson("[]"));
}

void test_list_names_become_flags(void) {
  TEST_ASSERT_EQUAL_UINT32(CANARY, parseFeatureFlags(String("canary")));
  TEST_ASSERT_EQUAL_UINT32(CANARY, parseFeatureFlags(String("  not_a_flag  canary ")));
  TEST_ASSERT_EQUAL_UINT32(0, parseFeatureFlags(String("canary2 can")));
  TEST_ASSERT_EQUAL_UINT32(0, parseFeatureFlags(String("")));
}

void test_names_of_an_empty_set_are_empty(void) { TEST_ASSERT_EQUAL_STRING("", featureFlagNames(0).c_str()); }

void test_nothing_is_enabled_before_load(void) {
  MemoryPersistence persistence;
  persistence.writeString(FeatureFlags::KEY, "canary");
  FeatureFlags flags(persistence);

  TEST_ASSERT_FALSE(flags.enabled(FeatureFlag::CANARY));
}

void test_load_puts_the_saved_flags_in_force(void) {
  MemoryPersistence persistence;
  persistence.writeString(FeatureFlags::KEY, "canary");
  FeatureFlags flags(persistence);

  flags.load(false);

  TEST_ASSERT_TRUE(flags.enabled(FeatureFlag::CANARY));
  TEST_ASSERT_EQUAL_STRING("canary", flags.names().c_str());
}

void test_load_with_nothing_saved_enables_nothing(void) {
  MemoryPersistence persistence;
  FeatureFlags flags(persistence);

  flags.load(false);

  TEST_ASSERT_FALSE(flags.enabled(FeatureFlag::CANARY));
  TEST_ASSERT_EQUAL_STRING("", flags.names().c_str());
}

// A flag an older or newer firmware saved, which this one does not have.
void test_load_skips_saved_names_it_does_not_know(void) {
  MemoryPersistence persistence;
  persistence.writeString(FeatureFlags::KEY, "retired_flag canary");
  FeatureFlags flags(persistence);

  flags.load(false);

  TEST_ASSERT_EQUAL_STRING("canary", flags.names().c_str());
}

void test_apply_takes_effect_at_once_and_is_saved(void) {
  MemoryPersistence persistence;
  FeatureFlags flags(persistence);
  flags.load(false);

  flags.apply(CANARY);

  TEST_ASSERT_TRUE(flags.enabled(FeatureFlag::CANARY));
  TEST_ASSERT_EQUAL_STRING("canary", persistence.readString(FeatureFlags::KEY, "").c_str());
}

void test_apply_of_an_empty_set_turns_the_flags_off(void) {
  MemoryPersistence persistence;
  persistence.writeString(FeatureFlags::KEY, "canary");
  FeatureFlags flags(persistence);
  flags.load(false);

  flags.apply(0);

  TEST_ASSERT_FALSE(flags.enabled(FeatureFlag::CANARY));
  TEST_ASSERT_FALSE(persistence.recordExists(FeatureFlags::KEY));
}

void test_apply_skips_the_write_when_unchanged(void) {
  MemoryPersistence persistence;
  FeatureFlags flags(persistence);
  flags.load(false);

  flags.apply(0);
  TEST_ASSERT_EQUAL_UINT32(0, persistence.writeCount);
  TEST_ASSERT_FALSE(persistence.recordExists(FeatureFlags::KEY));

  flags.apply(CANARY);
  flags.apply(CANARY);
  TEST_ASSERT_EQUAL_UINT32(1, persistence.writeCount);
}

void test_safe_mode_keeps_the_saved_flags_off(void) {
  MemoryPersistence persistence;
  persistence.writeString(FeatureFlags::KEY, "canary");
  FeatureFlags flags(persistence);

  flags.load(true);

  TEST_ASSERT_FALSE(flags.enabled(FeatureFlag::CANARY));
  TEST_ASSERT_EQUAL_STRING("", flags.names().c_str());
  TEST_ASSERT_EQUAL_STRING("canary", persistence.readString(FeatureFlags::KEY, "").c_str());
}

// The server's answer is saved for the next wake, but cannot turn a flag back on in this one.
void test_safe_mode_saves_an_answer_without_applying_it(void) {
  MemoryPersistence persistence;
  FeatureFlags flags(persistence);
  flags.load(true);

  flags.apply(CANARY);

  TEST_ASSERT_FALSE(flags.enabled(FeatureFlag::CANARY));
  TEST_ASSERT_EQUAL_STRING("canary", persistence.readString(FeatureFlags::KEY, "").c_str());
}

void test_safe_mode_still_lets_the_server_turn_a_flag_off(void) {
  MemoryPersistence persistence;
  persistence.writeString(FeatureFlags::KEY, "canary");
  FeatureFlags flags(persistence);
  flags.load(true);

  flags.apply(0);

  TEST_ASSERT_FALSE(persistence.recordExists(FeatureFlags::KEY));
}

void setUp(void) {}

void tearDown(void) {}

void process() {
  UNITY_BEGIN();
  RUN_TEST(test_nvs_key_and_names_are_stable);
  RUN_TEST(test_array_names_become_flags);
  RUN_TEST(test_array_skips_unknown_names_and_other_values);
  RUN_TEST(test_list_names_become_flags);
  RUN_TEST(test_names_of_an_empty_set_are_empty);
  RUN_TEST(test_nothing_is_enabled_before_load);
  RUN_TEST(test_load_puts_the_saved_flags_in_force);
  RUN_TEST(test_load_with_nothing_saved_enables_nothing);
  RUN_TEST(test_load_skips_saved_names_it_does_not_know);
  RUN_TEST(test_apply_takes_effect_at_once_and_is_saved);
  RUN_TEST(test_apply_of_an_empty_set_turns_the_flags_off);
  RUN_TEST(test_apply_skips_the_write_when_unchanged);
  RUN_TEST(test_safe_mode_keeps_the_saved_flags_off);
  RUN_TEST(test_safe_mode_saves_an_answer_without_applying_it);
  RUN_TEST(test_safe_mode_still_lets_the_server_turn_a_flag_off);
  UNITY_END();
}

int main(int argc, char **argv) {
  process();
  return 0;
}
