#include <unity.h>
#include <wifi_rejoin.h>

static const uint8_t address[6] = {0x02, 1, 2, 3, 4, 5};

void test_only_the_saved_network_can_use_a_fresh_hint() {
  WifiRejoinHint hint{};
  TEST_ASSERT_FALSE(hint.matches("home"));
  hint.remember("home", address, 6, -62);
  TEST_ASSERT_TRUE(hint.matches("home"));
  TEST_ASSERT_EQUAL_UINT8_ARRAY(address, hint.bssid, 6);
  TEST_ASSERT_FALSE(hint.matches("home2"));
  TEST_ASSERT_FALSE(hint.matches("hom"));
  hint.uses = WifiRejoinHint::maxUses;
  TEST_ASSERT_FALSE(hint.matches("home"));
}

void test_weak_invalid_or_non_native_ap_forces_full_scan() {
  WifiRejoinHint hint{};
  hint.remember("home", address, 6, -75);
  TEST_ASSERT_TRUE(hint.matches("home"));
  hint.remember("home", address, 6, -76);
  TEST_ASSERT_FALSE(hint.matches("home"));
  hint.remember("home", address, 1, 0);
  TEST_ASSERT_FALSE(hint.matches("home"));
  hint.remember("home", address, 36, -50);
  TEST_ASSERT_FALSE(hint.matches("home"));
  hint.remember("home", nullptr, 1, -50);
  TEST_ASSERT_FALSE(hint.matches("home"));
}

void test_maximum_length_ssid_is_preserved() {
  WifiRejoinHint hint{};
  const char *name = "12345678901234567890123456789012";
  hint.remember(name, address, 11, -67);
  TEST_ASSERT_TRUE(hint.matches(name));
  hint.remember("123456789012345678901234567890123", address, 11, -67);
  TEST_ASSERT_FALSE(hint.matches(name));
}

void test_channel_changes_are_learned_without_extending_the_hint() {
  WifiRejoinHint hint{};
  hint.remember("home", address, 1, -60);
  for (unsigned i = 0; i < WifiRejoinHint::maxUses; ++i) {
    TEST_ASSERT_TRUE(hint.matches("home"));
    TEST_ASSERT_TRUE(hint.confirm(address, 11, -65));
    TEST_ASSERT_EQUAL_UINT8(11, hint.channel);
  }
  TEST_ASSERT_FALSE(hint.matches("home"));
}

void test_weak_or_mismatched_rejoin_drops_pin_before_fallback() {
  const uint8_t other[] = {0x02, 1, 2, 3, 4, 6};
  WifiRejoinHint hint{};
  hint.remember("home", address, 6, -60);
  TEST_ASSERT_FALSE(hint.confirm(address, 6, -76));
  TEST_ASSERT_FALSE(hint.matches("home"));
  hint.remember("home", address, 6, -60);
  TEST_ASSERT_FALSE(hint.confirm(other, 6, -60));
  TEST_ASSERT_FALSE(hint.matches("home"));
  hint.remember("home", other, 11, -60);
  TEST_ASSERT_TRUE(hint.matches("home"));
  TEST_ASSERT_EQUAL_UINT8_ARRAY(other, hint.bssid, 6);
  TEST_ASSERT_EQUAL_UINT8(0, hint.uses);
}

void test_invalid_bssids_are_never_pinned() {
  const uint8_t zero[6] = {};
  const uint8_t multicast[] = {1, 2, 3, 4, 5, 6};
  WifiRejoinHint hint{};
  hint.remember("home", zero, 1, -50);
  TEST_ASSERT_FALSE(hint.matches("home"));
  hint.remember("home", multicast, 1, -50);
  TEST_ASSERT_FALSE(hint.matches("home"));
  hint.remember("home", address, 1, -50);
  memset(hint.bssid, 0, sizeof(hint.bssid));
  TEST_ASSERT_FALSE(hint.matches("home"));
}

void setUp() {}
void tearDown() {}

int main(int, char **) {
  UNITY_BEGIN();
  RUN_TEST(test_only_the_saved_network_can_use_a_fresh_hint);
  RUN_TEST(test_weak_invalid_or_non_native_ap_forces_full_scan);
  RUN_TEST(test_maximum_length_ssid_is_preserved);
  RUN_TEST(test_channel_changes_are_learned_without_extending_the_hint);
  RUN_TEST(test_weak_or_mismatched_rejoin_drops_pin_before_fallback);
  RUN_TEST(test_invalid_bssids_are_never_pinned);
  return UNITY_END();
}
