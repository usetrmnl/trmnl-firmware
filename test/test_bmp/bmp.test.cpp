#include <bmp.h>
#include <fstream>
#include <string.h>
#include <unity.h>
#include <vector>

std::vector<uint8_t> readBMPFile(const char *filename) {
  try {
    std::ifstream file(filename, std::ios::binary);
    if (!file.is_open()) {
      throw std::runtime_error("Failed to open BMP file.");
    }

    // Get the size of the file
    file.seekg(0, std::ios::end);
    std::streampos fileSize = file.tellg();
    file.seekg(0, std::ios::beg);

    // Create a vector to hold file data
    std::vector<uint8_t> buffer(fileSize);

    // Read the file data into the vector
    file.read(reinterpret_cast<char *>(buffer.data()), fileSize);
    file.close();

    return buffer;
  } catch (const std::exception &e) {
    TEST_FAIL_MESSAGE(e.what());
  }
}

void test_parseBMPHeader_BMP_NO_ERR(void) {
  auto bmp_data = readBMPFile("./test.bmp");
  bool image_reverse = false;

  bmp_err_e result = parseBMPHeader(bmp_data.data(), bmp_data.size(), image_reverse);

  TEST_ASSERT_EQUAL(BMP_NO_ERR, result);
  TEST_ASSERT_EQUAL(false, image_reverse);
}

void test_parseBMPHeader_BMP_NO_ERR_reversed(void) {
  auto bmp_data = readBMPFile("./test.bmp");
  bool image_reverse = false;

  bmp_data[54] = 255;
  bmp_data[55] = 255;
  bmp_data[56] = 255;
  bmp_data[57] = 0;
  bmp_data[58] = 0;
  bmp_data[59] = 0;
  bmp_data[60] = 0;
  bmp_data[61] = 0;

  TEST_ASSERT_EQUAL(BMP_NO_ERR, parseBMPHeader(bmp_data.data(), bmp_data.size(), image_reverse));
  TEST_ASSERT_EQUAL(true, image_reverse);
}

void test_bmpNormalizePolarity_standard(void) {
  auto bmp_data = readBMPFile("./test.bmp");
  uint8_t pixels[2] = {0x0f, 0xa5};

  TEST_ASSERT_FALSE(bmpIsPaletteReversed(bmp_data.data()));
  bmpNormalizePolarity(bmp_data.data(), pixels, sizeof(pixels));
  TEST_ASSERT_EQUAL_HEX8(0x0f, pixels[0]);
  TEST_ASSERT_EQUAL_HEX8(0xa5, pixels[1]);
}

void test_bmpNormalizePolarity_reversed(void) {
  auto bmp_data = readBMPFile("./test.bmp");
  uint8_t pixels[2] = {0x0f, 0xa5};

  bmp_data[54] = 255;
  bmp_data[55] = 255;
  bmp_data[56] = 255;
  bmp_data[58] = 0;
  bmp_data[59] = 0;
  bmp_data[60] = 0;

  TEST_ASSERT_TRUE(bmpIsPaletteReversed(bmp_data.data()));
  bmpNormalizePolarity(bmp_data.data(), pixels, sizeof(pixels));
  TEST_ASSERT_EQUAL_HEX8(0xf0, pixels[0]);
  TEST_ASSERT_EQUAL_HEX8(0x5a, pixels[1]);
}

void test_bmp_cache_preserves_rows_and_palette(void) {
  for (bool reversed : {false, true}) {
    auto bmp = readBMPFile("./test.bmp");
    if (reversed) {
      memset(&bmp[54], 255, 3);
      memset(&bmp[58], 0, 3);
    }
    bmp[62] = 0x12;
    bmp[62 + 479 * 100] = 0x34;
    const auto original = bmp;
    TEST_ASSERT_FALSE(bmpSwapPixelLayout(bmp.data(), 48061));
    TEST_ASSERT_TRUE(bmpSwapPixelLayout(bmp.data(), bmp.size()));
    TEST_ASSERT_EQUAL_HEX8(reversed ? 0xcb : 0x34, bmp[62]);
    TEST_ASSERT_EQUAL_HEX8(reversed ? 0xed : 0x12, bmp[62 + 479 * 100]);
    TEST_ASSERT_TRUE(bmpSwapPixelLayout(bmp.data(), bmp.size()));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(original.data(), bmp.data(), bmp.size());
  }
}

void test_reject_incomplete_or_unsupported_bitmap(void) {
  auto bmp = readBMPFile("./test.bmp");
  bool reversed = false;
  TEST_ASSERT_EQUAL(BMP_BAD_SIZE, parseBMPHeader(nullptr, 0, reversed));
  TEST_ASSERT_EQUAL(BMP_BAD_SIZE, parseBMPHeader(bmp.data(), 61, reversed));
  TEST_ASSERT_EQUAL(BMP_BAD_SIZE, parseBMPHeader(bmp.data(), bmp.size() - 1, reversed));
  bmp[10] = 63;
  TEST_ASSERT_EQUAL(BMP_INVALID_OFFSET, parseBMPHeader(bmp.data(), bmp.size(), reversed));
  bmp[10] = 62;
  bmp[30] = 1;
  TEST_ASSERT_EQUAL(BMP_BAD_SIZE, parseBMPHeader(bmp.data(), bmp.size(), reversed));
}

void test_parseBMPHeader_NOT_BMP(void) {
  auto bmp_data = readBMPFile("./test.bmp");
  bool image_reverse = false;

  bmp_data[0] = 'A';

  TEST_ASSERT_EQUAL(BMP_NOT_BMP, parseBMPHeader(bmp_data.data(), bmp_data.size(), image_reverse));
}

void test_parseBMPHeader_BMP_BAD_SIZE(void) {
  auto bmp_data = readBMPFile("./test.bmp");
  bool image_reverse = false;

  bmp_data[18] = 123;

  TEST_ASSERT_EQUAL(BMP_BAD_SIZE, parseBMPHeader(bmp_data.data(), bmp_data.size(), image_reverse));
}

void test_parseBMPHeader_BMP_COLOR_SCHEME_FAILED(void) {
  auto bmp_data = readBMPFile("./test.bmp");
  bool image_reverse = false;

  bmp_data[54] = 123;

  TEST_ASSERT_EQUAL(BMP_COLOR_SCHEME_FAILED, parseBMPHeader(bmp_data.data(), bmp_data.size(), image_reverse));
}

void test_parseBMPHeader_BMP_INVALID_OFFSET(void) {
  auto bmp_data = readBMPFile("./test.bmp");
  bool image_reverse = false;

  bmp_data[10] = 5;

  TEST_ASSERT_EQUAL(BMP_INVALID_OFFSET, parseBMPHeader(bmp_data.data(), bmp_data.size(), image_reverse));
}

void setUp(void) {
  // set stuff up here
}

void tearDown(void) {
  // clean stuff up here
}

void process() {
  UNITY_BEGIN();
  RUN_TEST(test_parseBMPHeader_BMP_NO_ERR);
  RUN_TEST(test_parseBMPHeader_BMP_NO_ERR_reversed);
  RUN_TEST(test_bmp_cache_preserves_rows_and_palette);
  RUN_TEST(test_bmpNormalizePolarity_standard);
  RUN_TEST(test_bmpNormalizePolarity_reversed);
  RUN_TEST(test_reject_incomplete_or_unsupported_bitmap);
  RUN_TEST(test_parseBMPHeader_NOT_BMP);
  RUN_TEST(test_parseBMPHeader_BMP_BAD_SIZE);
  RUN_TEST(test_parseBMPHeader_BMP_COLOR_SCHEME_FAILED);
  RUN_TEST(test_parseBMPHeader_BMP_INVALID_OFFSET);
  UNITY_END();
}

int main(int argc, char **argv) {
  process();
  return 0;
}