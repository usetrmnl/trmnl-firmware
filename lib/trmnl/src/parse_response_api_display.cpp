
#include <ArduinoJson.h>
#include <http_utils.h>
#include <special_function.h>
#include <trmnl_log.h>

#include "api_response_parsing.h"

ApiDisplayResponse parseResponse_apiDisplay(String &payload) {
  JsonDocument doc;
  DeserializationError error = deserializeJson(doc, payload);

  if (error) {
    Log_error("JSON deserialization error.");
    return ApiDisplayResponse{
        .outcome = ApiDisplayOutcome::DeserializationError,
        .error_detail = error.c_str(),
        .status = 0,
        .image_url = "",
        .image_url_timeout = 0,
        .filename = "",
        .update_firmware = false,
        .maximum_compatibility = false,
        .firmware_url = "",
        .refresh_rate = 0,
        .temp_profile = 0,
        .missing_clock_fix = false,
        .reset_firmware = false,
        .special_function = SF_NONE,
        .action = "",
        .verbose_logging = ""};
  }
  String special_function_str = doc["special_function"];
  // Convert the temperature profile ("default", "a", "b", "c")
  // into an integer value (0,1,2,3)
  String tp = doc["temperature_profile"];
  uint32_t u32TP = 0; // default
  if (tp == "a")
    u32TP = 1;
  else if (tp == "b")
    u32TP = 2;
//     else if (tp == "c") u32TP = 3;

  return ApiDisplayResponse{
      .outcome = ApiDisplayOutcome::Ok,
      .error_detail = "",
      .status = doc["status"],
      .image_url = doc["image_url"] | "",
      .image_url_timeout = doc["image_url_timeout"],
      .filename = doc["filename"] | "",
      .update_firmware = doc["update_firmware"],
      // server doesn't return this flag if device.firmware_version <= 1.6.2
      .maximum_compatibility = doc["maximum_compatibility"] | false,
      .firmware_url = doc["firmware_url"] | "",
      .firmware_release = doc["firmware_release"] | 0u,
      .firmware_signature = doc["firmware_signature"] | "",
      .refresh_rate = doc["refresh_rate"],
      .temp_profile = u32TP,
      .missing_clock_fix = doc["missing_clock_fix"] | false,
      .reset_firmware = doc["reset_firmware"],
      .special_function = parseSpecialFunction(special_function_str),
      .action = doc["action"] | "",
      .verbose_logging = doc["verbose_logging"] | "",
      .power_good_timeout = doc["power_good_timeout"] | 0u};
}

String localOtaMessage(const ApiDisplayResponse &response, const String &baseUrl, uint32_t currentRelease) {
  const String &url = response.firmware_url;
  const String prefix = httpOriginOf(baseUrl) + "/api/trmnl/firmware/";
  if (!response.update_firmware || response.reset_firmware || response.status != 0 ||
      response.firmware_release <= currentRelease || !isSameOrigin(url, baseUrl) || !url.startsWith(prefix) ||
      url.length() != prefix.length() + 68 || url.length() >= 1024 || !url.endsWith(".bin"))
    return "";
  const String digest = url.substring(prefix.length(), prefix.length() + 64);
  for (unsigned i = 0; i < digest.length(); ++i) {
    const char c = digest[i];
    if (!(c >= '0' && c <= '9') && !(c >= 'a' && c <= 'f')) return "";
  }
  return String("TRMNL_X_local_verified:") + String(response.firmware_release) + ":" + digest;
}

bool restrictLocalDisplayResponse(ApiDisplayResponse &response, bool authenticatedUpdate) {
  response.update_firmware =
    authenticatedUpdate && response.update_firmware && !response.reset_firmware && response.status == 0;
  response.reset_firmware = false;
  if (!response.update_firmware) response.firmware_url = "";
  response.verbose_logging = "";
  return response.status != 500;
}
