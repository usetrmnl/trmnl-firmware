#include <http_utils.h>
#include <unity.h>

// --- httpOriginOf ----------------------------------------------------------

void test_origin_strips_path(void) {
  TEST_ASSERT_EQUAL_STRING("https://trmnl.app", httpOriginOf("https://trmnl.app/api/display").c_str());
}

void test_origin_keeps_port(void) {
  TEST_ASSERT_EQUAL_STRING("http://192.168.1.24:8080",
                           httpOriginOf("http://192.168.1.24:8080/img/mock-1.png?x=1").c_str());
}

void test_origin_without_path_is_unchanged(void) {
  TEST_ASSERT_EQUAL_STRING("https://trmnl.app", httpOriginOf("https://trmnl.app").c_str());
}

void test_origin_without_scheme_is_unchanged(void) {
  TEST_ASSERT_EQUAL_STRING("trmnl.app/api", httpOriginOf("trmnl.app/api").c_str());
}

// --- resolveRedirectLocation -----------------------------------------------

void test_redirect_absolute_http_location_wins(void) {
  TEST_ASSERT_EQUAL_STRING("http://cdn.example/img.png",
                           resolveRedirectLocation("http://cdn.example/img.png", "https://trmnl.app").c_str());
}

void test_redirect_absolute_https_location_wins(void) {
  TEST_ASSERT_EQUAL_STRING("https://cdn.example/img.png",
                           resolveRedirectLocation("https://cdn.example/img.png", "https://trmnl.app").c_str());
}

void test_redirect_relative_location_is_appended_to_origin(void) {
  TEST_ASSERT_EQUAL_STRING("https://trmnl.app/api/display?v=2",
                           resolveRedirectLocation("/api/display?v=2", "https://trmnl.app").c_str());
}

// --- isSameOrigin ----------------------------------------------------------

void test_same_origin_true_for_prefix(void) {
  TEST_ASSERT_TRUE(isSameOrigin("https://trmnl.app/images/a.bmp", "https://trmnl.app"));
}

void test_same_origin_false_for_other_host(void) {
  TEST_ASSERT_FALSE(isSameOrigin("https://s3.amazonaws.com/trmnl/a.bmp", "https://trmnl.app"));
}

void test_same_origin_false_for_empty_base(void) {
  TEST_ASSERT_FALSE(isSameOrigin("https://trmnl.app/images/a.bmp", ""));
}

// --- sniffImageContentType -------------------------------------------------

void test_sniff_bmp(void) {
  const uint8_t bmp[] = {'B', 'M', 0x3E, 0xBB};
  TEST_ASSERT_EQUAL_STRING("image/bmp", sniffImageContentType(bmp, sizeof(bmp)));
}

void test_sniff_png(void) {
  const uint8_t png[] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A, 0x00};
  TEST_ASSERT_EQUAL_STRING("image/png", sniffImageContentType(png, sizeof(png)));
}

void test_sniff_jpeg(void) {
  const uint8_t jpg[] = {0xFF, 0xD8, 0xFF, 0xE0};
  TEST_ASSERT_EQUAL_STRING("image/jpeg", sniffImageContentType(jpg, sizeof(jpg)));
}

void test_sniff_garbage_is_null(void) {
  const uint8_t junk[] = {'{', '"', 's', 't'};
  TEST_ASSERT_NULL(sniffImageContentType(junk, sizeof(junk)));
}

void test_sniff_too_short_is_null(void) {
  const uint8_t one[] = {'B'};
  TEST_ASSERT_NULL(sniffImageContentType(one, sizeof(one)));
  TEST_ASSERT_NULL(sniffImageContentType(nullptr, 0));
}

// --- shouldFastRetry -------------------------------------------------------

void test_retry_transport_errors(void) {
  TEST_ASSERT_TRUE(shouldFastRetry(-1, HTTPS_UNABLE_TO_CONNECT)); // HTTPC_ERROR_CONNECTION_REFUSED / modem timeout
  TEST_ASSERT_TRUE(shouldFastRetry(-11, HTTPS_UNABLE_TO_CONNECT)); // HTTPC_ERROR_READ_TIMEOUT
  TEST_ASSERT_TRUE(shouldFastRetry(0, HTTPS_UNABLE_TO_CONNECT)); // no client / modem ERROR
}

void test_retry_server_errors(void) {
  TEST_ASSERT_TRUE(shouldFastRetry(500, HTTPS_RESPONSE_CODE_INVALID));
  TEST_ASSERT_TRUE(shouldFastRetry(502, HTTPS_RESPONSE_CODE_INVALID));
  TEST_ASSERT_TRUE(shouldFastRetry(503, HTTPS_RESPONSE_CODE_INVALID));
  TEST_ASSERT_TRUE(shouldFastRetry(599, HTTPS_RESPONSE_CODE_INVALID));
}

void test_retry_request_timeout(void) { TEST_ASSERT_TRUE(shouldFastRetry(408, HTTPS_RESPONSE_CODE_INVALID)); }

void test_no_retry_success_and_redirects(void) {
  TEST_ASSERT_FALSE(shouldFastRetry(200, HTTPS_RESPONSE_CODE_INVALID));
  TEST_ASSERT_FALSE(shouldFastRetry(301, HTTPS_RESPONSE_CODE_INVALID));
  TEST_ASSERT_FALSE(shouldFastRetry(307, HTTPS_RESPONSE_CODE_INVALID));
}

void test_no_retry_deterministic_client_errors(void) {
  TEST_ASSERT_FALSE(shouldFastRetry(400, HTTPS_RESPONSE_CODE_INVALID));
  TEST_ASSERT_FALSE(shouldFastRetry(401, HTTPS_RESPONSE_CODE_INVALID));
  TEST_ASSERT_FALSE(shouldFastRetry(404, HTTPS_RESPONSE_CODE_INVALID));
  TEST_ASSERT_FALSE(shouldFastRetry(429, HTTPS_RESPONSE_CODE_INVALID));
  TEST_ASSERT_FALSE(shouldFastRetry(499, HTTPS_RESPONSE_CODE_INVALID));
}

void test_no_retry_above_5xx(void) { TEST_ASSERT_FALSE(shouldFastRetry(600, HTTPS_RESPONSE_CODE_INVALID)); }

void test_retry_body_cut_short_after_ok(void) { TEST_ASSERT_TRUE(shouldFastRetry(200, HTTPS_TIMED_OUT)); }

// --- dnsFailureReason ------------------------------------------------------

void test_dns_failed_lookup_names_the_host(void) {
  TEST_ASSERT_EQUAL_STRING("DNS gave no usable address for trmnl.app",
                           dnsFailureReason("trmnl.app", false, "0.0.0.0").c_str());
}

void test_dns_zero_address_is_not_usable(void) {
  TEST_ASSERT_EQUAL_STRING("DNS answered 0.0.0.0 for trmnl.app: not a usable IPv4 address",
                           dnsFailureReason("trmnl.app", true, "0.0.0.0").c_str());
}

void test_dns_ipv6_address_is_not_usable(void) {
  TEST_ASSERT_EQUAL_STRING("DNS answered 2001:db8::1 for trmnl.app: not a usable IPv4 address",
                           dnsFailureReason("trmnl.app", true, "2001:db8::1").c_str());
}

void test_dns_ipv4_address_is_usable(void) {
  TEST_ASSERT_EQUAL_STRING("", dnsFailureReason("trmnl.app", true, "10.0.2.2").c_str());
}

// --- runner ----------------------------------------------------------------

void setUp(void) {}
void tearDown(void) {}

void process() {
  UNITY_BEGIN();
  RUN_TEST(test_origin_strips_path);
  RUN_TEST(test_origin_keeps_port);
  RUN_TEST(test_origin_without_path_is_unchanged);
  RUN_TEST(test_origin_without_scheme_is_unchanged);
  RUN_TEST(test_redirect_absolute_http_location_wins);
  RUN_TEST(test_redirect_absolute_https_location_wins);
  RUN_TEST(test_redirect_relative_location_is_appended_to_origin);
  RUN_TEST(test_same_origin_true_for_prefix);
  RUN_TEST(test_same_origin_false_for_other_host);
  RUN_TEST(test_same_origin_false_for_empty_base);
  RUN_TEST(test_sniff_bmp);
  RUN_TEST(test_sniff_png);
  RUN_TEST(test_sniff_jpeg);
  RUN_TEST(test_sniff_garbage_is_null);
  RUN_TEST(test_sniff_too_short_is_null);
  RUN_TEST(test_retry_transport_errors);
  RUN_TEST(test_retry_server_errors);
  RUN_TEST(test_retry_request_timeout);
  RUN_TEST(test_no_retry_success_and_redirects);
  RUN_TEST(test_no_retry_deterministic_client_errors);
  RUN_TEST(test_no_retry_above_5xx);
  RUN_TEST(test_retry_body_cut_short_after_ok);
  RUN_TEST(test_dns_failed_lookup_names_the_host);
  RUN_TEST(test_dns_zero_address_is_not_usable);
  RUN_TEST(test_dns_ipv6_address_is_not_usable);
  RUN_TEST(test_dns_ipv4_address_is_usable);
  UNITY_END();
}

int main(int argc, char **argv) {
  process();
  return 0;
}
