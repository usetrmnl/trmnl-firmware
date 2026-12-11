#include <image_cache.h>
#include <string>
#include <unity.h>

static const char *name = "e876bee133f4ec6ac493ec7f7ed14595e62ad4b1b379e627e3d4f595b4db2bb6.png";
static const char *encoded = "/sha256-6Ha-4TP07GrEk-x_ftFFleYq1LGzeeYn49T1lbTbK7Y.png";
static const uint8_t png[] = {137, 80, 78,  71, 13, 10, 26, 10,  0,   0,  0,   13, 73,  72,  68,  82,  0,
                              0,   0,  8,   0,  0,  0,  1,  1,   0,   0,  0,   0,  203, 123, 210, 238, 0,
                              0,   0,  10,  73, 68, 65, 84, 120, 156, 99, 248, 15, 0,   1,   1,   1,   0,
                              177, 56, 246, 20, 0,  0,  0,  0,   73,  69, 78,  68, 174, 66,  96,  130};

// Native tests have no ESP crypto provider. Supply the externally computed digest for our fixture
// and verify the entire byte range and SHA-256 selector are passed to the provider.
static int fixtureHash(const uint8_t *data, size_t size, uint8_t *out, int is224) {
  const uint8_t digest[] = {232, 118, 190, 225, 51,  244, 236, 106, 196, 147, 236, 127, 126, 209, 69, 149,
                            230, 42,  212, 177, 179, 121, 230, 39,  227, 212, 245, 149, 180, 219, 43, 182};
  if (is224 || size != sizeof(png) || memcmp(data, png, size)) return -1;
  memcpy(out, digest, sizeof(digest));
  return 0;
}

void test_lossless_littlefs_key() {
  char path[image_hash::PATH_SIZE];
  TEST_ASSERT_TRUE(image_hash::makePath(name, path));
  TEST_ASSERT_EQUAL_STRING(encoded, path);
  TEST_ASSERT_TRUE(image_cache::isHashedPng(path));
  TEST_ASSERT_TRUE(image_hash::makePath("E876BEE133F4EC6AC493EC7F7ED14595E62AD4B1B379E627E3D4F595B4DB2BB6.png", path));
  TEST_ASSERT_EQUAL_STRING(encoded, path);
  // Names that collided under the old first-7 + last-17 rule must never share an RTC or disk key.
  for (size_t i = 0; i < 64; ++i) {
    std::string other(name);
    other[i] = other[i] == '0' ? '1' : '0';
    TEST_ASSERT_TRUE(image_hash::makePath(other.c_str(), path));
    TEST_ASSERT_NOT_EQUAL(0, strcmp(path, encoded));
    TEST_ASSERT_FALSE(image_hash::verify(path, png, sizeof(png), fixtureHash));
  }
}

void test_verify_full_encoded_payload_and_fail_closed() {
  TEST_ASSERT_TRUE(image_hash::verify(encoded, png, sizeof(png), fixtureHash));
  TEST_ASSERT_FALSE(image_hash::verify(encoded, png, sizeof(png) - 1, fixtureHash));
  TEST_ASSERT_FALSE(image_hash::verify(encoded, nullptr, 0, fixtureHash));
  TEST_ASSERT_FALSE(
    image_hash::verify(encoded, png, sizeof(png), [](const uint8_t *, size_t, uint8_t *, int) { return -1; }));
  uint8_t corrupted[sizeof(png)];
  memcpy(corrupted, png, sizeof(png));
  corrupted[50] ^= 1;
  TEST_ASSERT_FALSE(image_hash::verify(encoded, corrupted, sizeof(corrupted), fixtureHash));
}

void test_conventional_filenames_are_not_a_hash_contract() {
  char path[image_hash::PATH_SIZE];
  TEST_ASSERT_FALSE(image_hash::makePath("plugin-abcdef-1234567890", path));
  TEST_ASSERT_FALSE(image_hash::makePath("0123456789abcdefabcd.png", path));
  TEST_ASSERT_FALSE(image_hash::makePath((std::string(64, 'g') + ".png").c_str(), path));
  TEST_ASSERT_FALSE(image_hash::makePath((std::string(64, 'a') + ".jpg").c_str(), path));
  TEST_ASSERT_FALSE(image_hash::makePath((std::string(63, 'a') + ".png").c_str(), path));
  TEST_ASSERT_FALSE(image_hash::makePath((std::string(65, 'a') + ".png").c_str(), path));
  TEST_ASSERT_TRUE(image_hash::verify("/plugin-abcdef-1234567890", nullptr, 0, fixtureHash));
}

void setUp() {}
void tearDown() {}
int main() {
  UNITY_BEGIN();
  RUN_TEST(test_lossless_littlefs_key);
  RUN_TEST(test_verify_full_encoded_payload_and_fail_closed);
  RUN_TEST(test_conventional_filenames_are_not_a_hash_contract);
  return UNITY_END();
}
