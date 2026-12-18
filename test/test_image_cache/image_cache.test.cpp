#include <image_cache.h>
#include <unity.h>

void test_hash_retention() {
  const char *current = "/0123456789abcdefabcd.png";
  TEST_ASSERT_TRUE(image_cache::isHashedPng(current));
  TEST_ASSERT_TRUE(image_cache::protect(current, current, "/next"));
  TEST_ASSERT_TRUE(image_cache::protect("/logo.png", current, "/next"));
  TEST_ASSERT_FALSE(image_cache::isHashedPng("/other.png"));
  TEST_ASSERT_FALSE(image_cache::protect("/expired", current, "/next"));
}

void setUp() {}
void tearDown() {}
int main() {
  UNITY_BEGIN();
  RUN_TEST(test_hash_retention);
  return UNITY_END();
}
