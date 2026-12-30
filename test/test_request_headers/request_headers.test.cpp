#include <api-client/request_headers.h>
#include <special_function.h>
#include <unity.h>

// --- helpers ---------------------------------------------------------------

// Index of the first header with the given name, or -1 if not present.
static int indexOf(const HttpHeaderList &headers, const char *name) {
  for (size_t i = 0; i < headers.size(); ++i)
    if (headers[i].first == name) return (int)i;
  return -1;
}

static bool has(const HttpHeaderList &headers, const char *name) { return indexOf(headers, name) >= 0; }

// Value of the first header with the given name (empty String if absent).
static String valueOf(const HttpHeaderList &headers, const char *name) {
  int i = indexOf(headers, name);
  return i >= 0 ? headers[i].second : String();
}

static ApiDisplayInputs makeDisplayInputs() {
  ApiDisplayInputs inputs{};
  inputs.baseUrl = "https://example.com";
  inputs.apiKey = "test-token";
  inputs.friendlyId = "ABC123";
  inputs.updateSource = "scheduled";
  inputs.refreshRate = 900;
  inputs.macAddress = "AA:BB:CC:DD:EE:FF";
  inputs.batteryVoltage = 4.10f;
  inputs.firmwareVersion = "1.8.5";
  inputs.model = "og";
  inputs.rssi = -55;
  inputs.displayWidth = 800;
  inputs.displayHeight = 480;
  inputs.specialFunction = SF_NONE;
  inputs.specialFunctionChosen = false;
  inputs.usbStatus = UsbStatus::UNKNOWN;
  inputs.chargingStatus = ChargingStatus::UNKNOWN;
  inputs.imageCached = false;
  inputs.prevWakeTime = 42;
  inputs.resetReason = "ESP_RST_PANIC";
  return inputs;
}

// --- buildSetupHeaders -----------------------------------------------------

void test_setup_headers_names_and_order(void) {
  ApiSetupInputs inputs{};
  inputs.baseUrl = "https://example.com";
  inputs.macAddress = "AA:BB:CC:DD:EE:FF";
  inputs.firmwareVersion = "1.8.5";
  inputs.model = "og";
  inputs.displayWidth = 800;
  inputs.displayHeight = 480;
  inputs.rssi = -55;

  auto headers = buildSetupHeaders(inputs);

  TEST_ASSERT_EQUAL_UINT32(7, headers.size());
  TEST_ASSERT_EQUAL_STRING("ID", headers[0].first.c_str());
  TEST_ASSERT_EQUAL_STRING("Content-Type", headers[1].first.c_str());
  TEST_ASSERT_EQUAL_STRING("FW-Version", headers[2].first.c_str());
  TEST_ASSERT_EQUAL_STRING("Model", headers[3].first.c_str());
  TEST_ASSERT_EQUAL_STRING("Width", headers[4].first.c_str());
  TEST_ASSERT_EQUAL_STRING("Height", headers[5].first.c_str());
  TEST_ASSERT_EQUAL_STRING("RSSI", headers[6].first.c_str());

  TEST_ASSERT_EQUAL_STRING("AA:BB:CC:DD:EE:FF", valueOf(headers, "ID").c_str());
  TEST_ASSERT_EQUAL_STRING("application/json", valueOf(headers, "Content-Type").c_str());
  TEST_ASSERT_EQUAL_STRING("1.8.5", valueOf(headers, "FW-Version").c_str());
  TEST_ASSERT_EQUAL_STRING("og", valueOf(headers, "Model").c_str());
  TEST_ASSERT_EQUAL_STRING("800", valueOf(headers, "Width").c_str());
  TEST_ASSERT_EQUAL_STRING("480", valueOf(headers, "Height").c_str());
  TEST_ASSERT_EQUAL_STRING("-55", valueOf(headers, "RSSI").c_str());
}

void test_setup_headers_include_panel_id_when_set(void) {
  ApiSetupInputs inputs{};
  inputs.macAddress = "AA:BB:CC:DD:EE:FF";
  inputs.firmwareVersion = "1.8.5";
  inputs.model = "og";
  inputs.panelId = "0012ab34";

  auto headers = buildSetupHeaders(inputs);

  TEST_ASSERT_EQUAL_UINT32(8, headers.size());
  TEST_ASSERT_EQUAL_STRING("Panel-Rev", headers[4].first.c_str());
  TEST_ASSERT_EQUAL_STRING("0012ab34", valueOf(headers, "Panel-Rev").c_str());
}

// --- buildLogHeaders -------------------------------------------------------

void test_log_headers_names_and_values(void) {
  ApiLogInputs inputs;
  inputs.macAddress = "AA:BB:CC:DD:EE:FF";
  inputs.apiKey = "secret-key";

  auto headers = buildLogHeaders(inputs);

  TEST_ASSERT_EQUAL_UINT32(4, headers.size());
  TEST_ASSERT_EQUAL_STRING("ID", headers[0].first.c_str());
  TEST_ASSERT_EQUAL_STRING("Accept", headers[1].first.c_str());
  TEST_ASSERT_EQUAL_STRING("Access-Token", headers[2].first.c_str());
  TEST_ASSERT_EQUAL_STRING("Content-Type", headers[3].first.c_str());

  TEST_ASSERT_EQUAL_STRING("AA:BB:CC:DD:EE:FF", valueOf(headers, "ID").c_str());
  TEST_ASSERT_EQUAL_STRING("application/json, */*", valueOf(headers, "Accept").c_str());
  TEST_ASSERT_EQUAL_STRING("secret-key", valueOf(headers, "Access-Token").c_str());
  TEST_ASSERT_EQUAL_STRING("application/json", valueOf(headers, "Content-Type").c_str());
}

// --- buildDisplayHeaders ---------------------------------------------------

void test_display_headers_core_values(void) {
  auto inputs = makeDisplayInputs();
  auto headers = buildDisplayHeaders(inputs);

  TEST_ASSERT_EQUAL_STRING("AA:BB:CC:DD:EE:FF", valueOf(headers, "ID").c_str());
  TEST_ASSERT_EQUAL_STRING("application/json", valueOf(headers, "Content-Type").c_str());
  TEST_ASSERT_EQUAL_STRING("scheduled", valueOf(headers, "Update-Source").c_str());
  TEST_ASSERT_EQUAL_STRING("test-token", valueOf(headers, "Access-Token").c_str());
  TEST_ASSERT_EQUAL_STRING("900", valueOf(headers, "Refresh-Rate").c_str());
  TEST_ASSERT_TRUE(has(headers, "Battery-Voltage")); // exact float formatting is platform-dependent
  TEST_ASSERT_EQUAL_STRING("1.8.5", valueOf(headers, "FW-Version").c_str());
  TEST_ASSERT_EQUAL_STRING("og", valueOf(headers, "Model").c_str());
  TEST_ASSERT_EQUAL_STRING("false", valueOf(headers, "Image-Cached").c_str());
  TEST_ASSERT_EQUAL_STRING("42", valueOf(headers, "Wake-Time").c_str());
  TEST_ASSERT_EQUAL_STRING("ESP_RST_PANIC", valueOf(headers, "Reset-Reason").c_str());
  TEST_ASSERT_EQUAL_STRING("-55", valueOf(headers, "RSSI").c_str());
  TEST_ASSERT_EQUAL_STRING("true", valueOf(headers, "Temperature-Profile").c_str());
  TEST_ASSERT_EQUAL_STRING("800", valueOf(headers, "Width").c_str());
  TEST_ASSERT_EQUAL_STRING("480", valueOf(headers, "Height").c_str());
}

void test_og_supply_estimate(void) {
  auto inputs = makeDisplayInputs();
  for (float volts : {3.00f, 4.16f, 4.25f, 4.50f, 4.70f, 4.71f, 5.25f}) {
    inputs.batteryVoltage = volts;
    auto headers = buildDisplayHeaders(inputs);
    TEST_ASSERT_EQUAL_STRING(volts >= 4.50f ? "true" : "false", valueOf(headers, "USB-Connected-Estimate").c_str());
    TEST_ASSERT_FALSE(has(headers, "USB-Connected"));
    TEST_ASSERT_FALSE(has(headers, "Battery-Charging"));
    TEST_ASSERT_TRUE(has(headers, "Battery-Voltage"));
  }
  for (float volts : {-1.0f, 0.0f, 2.99f, 4.26f, 4.49f, 5.26f}) {
    inputs.batteryVoltage = volts;
    TEST_ASSERT_FALSE(has(buildDisplayHeaders(inputs), "USB-Connected-Estimate"));
  }
}

void test_og_estimate_never_overrides_hardware_or_applies_to_other_models(void) {
  auto inputs = makeDisplayInputs();
  inputs.usbStatus = UsbStatus::CONNECTED;
  auto headers = buildDisplayHeaders(inputs);
  TEST_ASSERT_EQUAL_STRING("true", valueOf(headers, "USB-Connected").c_str());
  TEST_ASSERT_FALSE(has(headers, "USB-Connected-Estimate"));
  inputs.usbStatus = UsbStatus::DISCONNECTED;
  inputs.batteryVoltage = 4.70f;
  headers = buildDisplayHeaders(inputs);
  TEST_ASSERT_EQUAL_STRING("false", valueOf(headers, "USB-Connected").c_str());
  TEST_ASSERT_FALSE(has(headers, "USB-Connected-Estimate"));
  inputs.usbStatus = UsbStatus::UNKNOWN;
  for (const char *model : {"og_gen2", "og_4clr", "x", "seeed_esp32c3"}) {
    inputs.model = model;
    TEST_ASSERT_FALSE(has(buildDisplayHeaders(inputs), "USB-Connected-Estimate"));
  }
}

// Update-Source and Temperature-Profile must always be present — these were the
// two headers historically missing from the modem (5 GHz) display path.
void test_display_headers_include_update_source_and_temperature_profile(void) {
  auto headers = buildDisplayHeaders(makeDisplayInputs());
  TEST_ASSERT_TRUE(has(headers, "Update-Source"));
  TEST_ASSERT_TRUE(has(headers, "Temperature-Profile"));
}

void test_display_headers_image_cached_reflects_input(void) {
  auto inputs = makeDisplayInputs();
  inputs.imageCached = true;
  auto headers = buildDisplayHeaders(inputs);
  TEST_ASSERT_EQUAL_STRING("true", valueOf(headers, "Image-Cached").c_str());
}

void test_display_headers_special_function_omitted_when_none(void) {
  auto inputs = makeDisplayInputs();
  inputs.specialFunction = SF_NONE;
  auto headers = buildDisplayHeaders(inputs);
  TEST_ASSERT_FALSE(has(headers, "special_function"));
}

void test_display_headers_special_function_present_when_set(void) {
  auto inputs = makeDisplayInputs();
  inputs.specialFunction = SF_IDENTIFY;
  auto headers = buildDisplayHeaders(inputs);
  TEST_ASSERT_TRUE(has(headers, "special_function"));
  TEST_ASSERT_EQUAL_STRING("true", valueOf(headers, "special_function").c_str());
}

void test_display_headers_special_function_named_when_chosen(void) {
  auto inputs = makeDisplayInputs();
  inputs.specialFunction = SF_REWIND;
  inputs.specialFunctionChosen = true;
  auto headers = buildDisplayHeaders(inputs);
  TEST_ASSERT_EQUAL_STRING("rewind", valueOf(headers, "special_function").c_str());
}

void test_display_headers_toggle_hold_named_when_chosen(void) {
  auto inputs = makeDisplayInputs();
  inputs.specialFunction = SF_TOGGLE_HOLD;
  inputs.specialFunctionChosen = true;
  auto headers = buildDisplayHeaders(inputs);
  TEST_ASSERT_EQUAL_STRING("toggle_hold", valueOf(headers, "special_function").c_str());
}

void test_display_headers_panel_id_omitted_when_empty(void) {
  auto headers = buildDisplayHeaders(makeDisplayInputs());
  TEST_ASSERT_EQUAL_INT(-1, indexOf(headers, "Panel-Rev"));
}

void test_display_headers_panel_id_present_when_set(void) {
  ApiDisplayInputs inputs = makeDisplayInputs();
  inputs.panelId = "0012ab34";
  auto headers = buildDisplayHeaders(inputs);
  TEST_ASSERT_EQUAL_STRING("0012ab34", valueOf(headers, "Panel-Rev").c_str());
}

void test_display_headers_wifi_band_2_4(void) {
  auto inputs = makeDisplayInputs();
  inputs.wifiBand = "2.4";
  auto headers = buildDisplayHeaders(inputs);
  TEST_ASSERT_EQUAL_STRING("2.4", valueOf(headers, "WiFi-Band").c_str());
}

void test_display_headers_wifi_band_5(void) {
  auto inputs = makeDisplayInputs();
  inputs.wifiBand = "5";
  auto headers = buildDisplayHeaders(inputs);
  TEST_ASSERT_EQUAL_STRING("5", valueOf(headers, "WiFi-Band").c_str());
}

void test_display_headers_wifi_band_omitted_when_empty(void) {
  auto inputs = makeDisplayInputs();
  inputs.wifiBand = "";
  auto headers = buildDisplayHeaders(inputs);
  TEST_ASSERT_FALSE(has(headers, "WiFi-Band"));
}

void test_display_headers_diagnostics_present_when_set(void) {
  auto inputs = makeDisplayInputs();
  inputs.diagnostics = "panel_power_ms=33";
  auto headers = buildDisplayHeaders(inputs);
  TEST_ASSERT_EQUAL_STRING("panel_power_ms=33", valueOf(headers, "Diagnostics").c_str());
}

void test_display_headers_diagnostics_omitted_when_empty(void) {
  auto headers = buildDisplayHeaders(makeDisplayInputs());
  TEST_ASSERT_FALSE(has(headers, "Diagnostics"));
}

// --- buildImageHeaders -----------------------------------------------------

// The image request carries only auth headers (ID + Access-Token), shared by
// the Wi-Fi and modem (5 GHz) image-download paths.
void test_image_headers_names_order_and_values(void) {
  auto inputs = makeDisplayInputs();
  auto headers = buildImageHeaders(inputs);

  TEST_ASSERT_EQUAL_UINT32(2, headers.size());
  TEST_ASSERT_EQUAL_STRING("ID", headers[0].first.c_str());
  TEST_ASSERT_EQUAL_STRING("Access-Token", headers[1].first.c_str());

  TEST_ASSERT_EQUAL_STRING("AA:BB:CC:DD:EE:FF", valueOf(headers, "ID").c_str());
  TEST_ASSERT_EQUAL_STRING("test-token", valueOf(headers, "Access-Token").c_str());
}

// --- formatHeaders ---------------------------------------------------------

void test_format_headers_newline_separated_no_trailing_newline(void) {
  HttpHeaderList headers;
  headers.push_back({"ID", "abc"});
  headers.push_back({"Content-Type", "application/json"});

  String formatted = formatHeaders(headers);

  TEST_ASSERT_EQUAL_STRING("ID: abc\nContent-Type: application/json", formatted.c_str());
}

void test_format_headers_empty_list_is_empty_string(void) {
  HttpHeaderList headers;
  TEST_ASSERT_EQUAL_STRING("", formatHeaders(headers).c_str());
}

void test_format_setup_headers_round_trip(void) {
  ApiSetupInputs inputs{};
  inputs.macAddress = "MAC";
  inputs.firmwareVersion = "9.9.9";
  inputs.model = "x";
  // baseUrl intentionally unused by the header builder

  String formatted = formatHeaders(buildSetupHeaders(inputs));
  TEST_ASSERT_EQUAL_STRING(
    "ID: MAC\nContent-Type: application/json\nFW-Version: 9.9.9\nModel: x\nWidth: 0\nHeight: 0\nRSSI: 0",
    formatted.c_str());
}

// --- runner ----------------------------------------------------------------

void setUp(void) {}
void tearDown(void) {}

void process() {
  UNITY_BEGIN();
  RUN_TEST(test_setup_headers_names_and_order);
  RUN_TEST(test_setup_headers_include_panel_id_when_set);
  RUN_TEST(test_log_headers_names_and_values);
  RUN_TEST(test_display_headers_core_values);
  RUN_TEST(test_og_supply_estimate);
  RUN_TEST(test_og_estimate_never_overrides_hardware_or_applies_to_other_models);
  RUN_TEST(test_display_headers_include_update_source_and_temperature_profile);
  RUN_TEST(test_display_headers_image_cached_reflects_input);
  RUN_TEST(test_display_headers_special_function_omitted_when_none);
  RUN_TEST(test_display_headers_special_function_present_when_set);
  RUN_TEST(test_display_headers_special_function_named_when_chosen);
  RUN_TEST(test_display_headers_toggle_hold_named_when_chosen);
  RUN_TEST(test_display_headers_panel_id_omitted_when_empty);
  RUN_TEST(test_display_headers_panel_id_present_when_set);
  RUN_TEST(test_display_headers_wifi_band_2_4);
  RUN_TEST(test_display_headers_wifi_band_5);
  RUN_TEST(test_display_headers_wifi_band_omitted_when_empty);
  RUN_TEST(test_display_headers_diagnostics_present_when_set);
  RUN_TEST(test_display_headers_diagnostics_omitted_when_empty);
  RUN_TEST(test_image_headers_names_order_and_values);
  RUN_TEST(test_format_headers_newline_separated_no_trailing_newline);
  RUN_TEST(test_format_headers_empty_list_is_empty_string);
  RUN_TEST(test_format_setup_headers_round_trip);
  UNITY_END();
}

int main(int argc, char **argv) {
  process();
  return 0;
}
