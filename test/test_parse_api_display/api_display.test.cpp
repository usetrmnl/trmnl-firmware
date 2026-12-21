#include <api_response_parsing.h>
#include <bmp.h>
#include <feature_flags.h>
#include <unity.h>

void assert_response_equal(ApiDisplayResponse expected, ApiDisplayResponse actual) {
  TEST_ASSERT_EQUAL(expected.outcome, actual.outcome);
  TEST_ASSERT_EQUAL_STRING(expected.image_url.c_str(), actual.image_url.c_str());
  TEST_ASSERT_EQUAL(expected.update_firmware, actual.update_firmware);
  TEST_ASSERT_EQUAL_STRING(expected.firmware_url.c_str(), actual.firmware_url.c_str());
  TEST_ASSERT_EQUAL_UINT64(expected.refresh_rate, actual.refresh_rate);
  TEST_ASSERT_EQUAL(expected.reset_firmware, actual.reset_firmware);
  TEST_ASSERT_EQUAL(expected.missing_clock_fix, actual.missing_clock_fix);
  TEST_ASSERT_EQUAL(expected.special_function, actual.special_function);
  TEST_ASSERT_EQUAL_STRING(expected.action.c_str(), actual.action.c_str());
}

void test_parseResponse_apiDisplay_success(void) {
  String input =
    "{\"status\":200,\"image_url\":\"http://example.com/"
    "foo.bmp\",\"filename\":\"empty_state\",\"update_firmware\":true,\"firmware_url\":\"https://example.com/"
    "firmware.bin\",\"refresh_rate\":123456,\"reset_firmware\":true,\"special_function\":\"identify\",\"action\":"
    "\"special_action\",\"missing_clock_fix\":true}";

  ApiDisplayResponse expected = {
      .outcome = ApiDisplayOutcome::Ok,
      .image_url = "http://example.com/foo.bmp",
      .filename = "empty_state",
      .update_firmware = true,
      .firmware_url = "https://example.com/firmware.bin",
      .refresh_rate = 123456,
      .missing_clock_fix = true,
      .reset_firmware = true,
      .special_function = SPECIAL_FUNCTION::SF_IDENTIFY,
      .action = "special_action"};

  assert_response_equal(expected, parseResponse_apiDisplay(input));
}

void test_parseResponse_apiDisplay_deserializationError(void) {
  String input = "invalid json";

  ApiDisplayResponse expected = {.outcome = ApiDisplayOutcome::DeserializationError};

  assert_response_equal(expected, parseResponse_apiDisplay(input));
}

void test_parseResponse_apiDisplay_missing_fields(void) {
  String input = "{}";

  ApiDisplayResponse expected = {
      .outcome = ApiDisplayOutcome::Ok,
      .image_url = "",
      .update_firmware = false,
      .firmware_url = "",
      .refresh_rate = 0,
      .missing_clock_fix = false,
      .reset_firmware = false,
      .special_function = SPECIAL_FUNCTION::SF_NONE,
      .action = ""};

  assert_response_equal(expected, parseResponse_apiDisplay(input));
}

void test_parseResponse_apiDisplay_treats_unknown_sf_as_none(void) {
  String input = "{\"status\":200,\"image_url\":\"http://example.com/"
                 "foo.bmp\",\"update_firmware\":true,\"firmware_url\":\"https://example.com/"
                 "firmware.bin\",\"refresh_rate\":123456,\"reset_firmware\":true,\"special_function\":\"unknown-"
                 "string\",\"action\":\"special_action\"}";

  auto parsed = parseResponse_apiDisplay(input);
  TEST_ASSERT_EQUAL(parsed.special_function, SPECIAL_FUNCTION::SF_NONE);
}

void test_parseResponse_apiDisplay_reads_power_good_timeout(void) {
  String input = "{\"status\":200,\"power_good_timeout\":7500}";

  TEST_ASSERT_EQUAL_UINT32(7500, parseResponse_apiDisplay(input).power_good_timeout);
}

void test_parseResponse_apiDisplay_power_good_timeout_defaults_to_zero(void) {
  String input = "{\"status\":200}";

  TEST_ASSERT_EQUAL_UINT32(0, parseResponse_apiDisplay(input).power_good_timeout);
}

void test_parseResponse_apiDisplay_reads_force_update_requested_at(void) {
  String input = "{\"status\":0,\"force_update_requested_at\":1797861600}";

  TEST_ASSERT_EQUAL_UINT32(1797861600, parseResponse_apiDisplay(input).force_update_requested_at);
}

void test_parseResponse_apiDisplay_force_update_requested_at_defaults_to_zero(void) {
  String missing = "{\"status\":0}";
  String null_value = "{\"status\":0,\"force_update_requested_at\":null}";

  TEST_ASSERT_EQUAL_UINT32(0, parseResponse_apiDisplay(missing).force_update_requested_at);
  TEST_ASSERT_EQUAL_UINT32(0, parseResponse_apiDisplay(null_value).force_update_requested_at);
}

void test_parseResponse_apiDisplay_reads_features(void) {
  String input = "{\"status\":0,\"features\":[\"canary\",\"not_a_flag\"]}";

  auto parsed = parseResponse_apiDisplay(input);
  TEST_ASSERT_TRUE(parsed.features_present);
  TEST_ASSERT_EQUAL_UINT32(1u << static_cast<uint8_t>(FeatureFlag::CANARY), parsed.features);
}

// An empty array turns every flag off, which is not the same as an answer without the array.
void test_parseResponse_apiDisplay_reads_empty_features(void) {
  String input = "{\"status\":0,\"features\":[]}";

  auto parsed = parseResponse_apiDisplay(input);
  TEST_ASSERT_TRUE(parsed.features_present);
  TEST_ASSERT_EQUAL_UINT32(0, parsed.features);
}

void test_parseResponse_apiDisplay_features_absent(void) {
  String without = "{\"status\":0}";
  String null_value = "{\"status\":0,\"features\":null}";
  String not_an_array = "{\"status\":0,\"features\":\"canary\"}";
  String invalid = "invalid json";

  TEST_ASSERT_FALSE(parseResponse_apiDisplay(without).features_present);
  TEST_ASSERT_FALSE(parseResponse_apiDisplay(null_value).features_present);
  TEST_ASSERT_FALSE(parseResponse_apiDisplay(not_an_array).features_present);
  TEST_ASSERT_FALSE(parseResponse_apiDisplay(invalid).features_present);
}

void setUp(void) {
  // set stuff up here
}

void tearDown(void) {
  // clean stuff up here
}

void process() {
  UNITY_BEGIN();
  RUN_TEST(test_parseResponse_apiDisplay_success);
  RUN_TEST(test_parseResponse_apiDisplay_deserializationError);
  RUN_TEST(test_parseResponse_apiDisplay_treats_unknown_sf_as_none);
  RUN_TEST(test_parseResponse_apiDisplay_missing_fields);
  RUN_TEST(test_parseResponse_apiDisplay_reads_power_good_timeout);
  RUN_TEST(test_parseResponse_apiDisplay_power_good_timeout_defaults_to_zero);
  RUN_TEST(test_parseResponse_apiDisplay_reads_force_update_requested_at);
  RUN_TEST(test_parseResponse_apiDisplay_force_update_requested_at_defaults_to_zero);
  RUN_TEST(test_parseResponse_apiDisplay_reads_features);
  RUN_TEST(test_parseResponse_apiDisplay_reads_empty_features);
  RUN_TEST(test_parseResponse_apiDisplay_features_absent);
  UNITY_END();
}

int main(int argc, char **argv) {
  process();
  return 0;
}