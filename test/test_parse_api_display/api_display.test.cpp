#include <api_response_parsing.h>
#include <bmp.h>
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

void test_local_policy_keeps_content_and_blocks_remote_maintenance(void) {
  String input = R"({"filename":"screen","refresh_rate":60,"update_firmware":true,"reset_firmware":true,
                     "firmware_url":"http://example.org/firmware","verbose_logging":"debug"})";
  auto response = parseResponse_apiDisplay(input);
  TEST_ASSERT_TRUE(response.update_firmware);
  TEST_ASSERT_TRUE(restrictLocalDisplayResponse(response));
  TEST_ASSERT_FALSE(response.update_firmware);
  TEST_ASSERT_FALSE(response.reset_firmware);
  TEST_ASSERT_TRUE(response.firmware_url.length() == 0);
  TEST_ASSERT_TRUE(response.verbose_logging.length() == 0);
  TEST_ASSERT_EQUAL_STRING("screen", response.filename.c_str());
  TEST_ASSERT_EQUAL_UINT32(60, response.refresh_rate);
  response.status = 500;
  TEST_ASSERT_FALSE(restrictLocalDisplayResponse(response));
}

void test_local_signed_offer_policy(void) {
  const String base = "http://panel.local";
  const String hash = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";
  const String path = "/api/trmnl/firmware/" + hash + ".bin";
  String input =
    R"({"update_firmware":true,"firmware_release":42,"firmware_signature":"30","verbose_logging":"debug"})";
  auto response = parseResponse_apiDisplay(input);
  response.firmware_url = base + path;
  TEST_ASSERT_EQUAL_STRING("30", response.firmware_signature.c_str());
  TEST_ASSERT_EQUAL_STRING(("TRMNL_X_local_verified:42:" + hash).c_str(), localOtaMessage(response, base, 41).c_str());
  TEST_ASSERT_EQUAL_UINT(0, localOtaMessage(response, base, 42).length());
  TEST_ASSERT_EQUAL_UINT(0, localOtaMessage(response, base, 43).length());
  TEST_ASSERT_EQUAL_UINT(0, localOtaMessage(response, "http://other.local", 41).length());
  auto valid = response;
  TEST_ASSERT_TRUE(restrictLocalDisplayResponse(valid, true));
  TEST_ASSERT_TRUE(valid.update_firmware);
  TEST_ASSERT_EQUAL_UINT(0, valid.verbose_logging.length());
  response.firmware_url = base + path + "?redirect";
  TEST_ASSERT_EQUAL_UINT(0, localOtaMessage(response, base, 41).length());
  response.firmware_url = base + path;
  response.reset_firmware = true;
  TEST_ASSERT_EQUAL_UINT(0, localOtaMessage(response, base, 41).length());
  TEST_ASSERT_TRUE(restrictLocalDisplayResponse(response, true));
  TEST_ASSERT_FALSE(response.update_firmware);
  TEST_ASSERT_FALSE(response.reset_firmware);
}

void setUp(void) {
  // set stuff up here
}

void tearDown(void) {
  // clean stuff up here
}

void process() {
  UNITY_BEGIN();
  RUN_TEST(test_local_signed_offer_policy);
  RUN_TEST(test_local_policy_keeps_content_and_blocks_remote_maintenance);
  RUN_TEST(test_parseResponse_apiDisplay_success);
  RUN_TEST(test_parseResponse_apiDisplay_deserializationError);
  RUN_TEST(test_parseResponse_apiDisplay_treats_unknown_sf_as_none);
  RUN_TEST(test_parseResponse_apiDisplay_missing_fields);
  RUN_TEST(test_parseResponse_apiDisplay_reads_power_good_timeout);
  RUN_TEST(test_parseResponse_apiDisplay_power_good_timeout_defaults_to_zero);
  UNITY_END();
}

int main(int argc, char **argv) {
  process();
  return 0;
}