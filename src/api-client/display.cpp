#include <api-client/display.h>
#include <api-client/request_headers.h>
#include <api_response_parsing.h>
#include <config.h>
#include <globals.h>
#include <inttypes.h>
#include <misc/sensor.h>
#include <services/http_retry_request.h>
#include <trmnl_log.h>
#ifdef TRMNL_OTA_RELEASE
#include <mbedtls/pk.h>
#include <mbedtls/sha256.h>

static bool trustedUpdate(const ApiDisplayResponse &reply, const String &base) {
  const String message = localOtaMessage(reply, base, TRMNL_OTA_RELEASE);
  const String &hex = reply.firmware_signature;
  uint8_t signature[72] = {}, hash[32];
  if (message.isEmpty() || !hex.length() || hex.length() > 2 * sizeof(signature) || hex.length() % 2) return false;
  for (unsigned i = 0; i < hex.length(); ++i) {
    const char c = hex[i];
    const char *digits = "0123456789abcdef";
    const char *p = strchr(digits, c);
    if (!c || !p) return false;
    signature[i / 2] = (signature[i / 2] << 4) | (p - digits);
  }
  static const unsigned char pem[] = TRMNL_OTA_PUBLIC_KEY;
  mbedtls_pk_context key;
  mbedtls_pk_init(&key);
  bool ok = mbedtls_sha256(reinterpret_cast<const unsigned char *>(message.c_str()), message.length(), hash, 0) == 0 &&
            mbedtls_pk_parse_public_key(&key, pem, sizeof(pem)) == 0 && mbedtls_pk_can_do(&key, MBEDTLS_PK_ECDSA) &&
            mbedtls_pk_get_bitlen(&key) == 256 &&
            mbedtls_pk_verify(&key, MBEDTLS_MD_SHA256, hash, sizeof(hash), signature, hex.length() / 2) == 0;
  mbedtls_pk_free(&key);
  return ok;
}
#endif
extern RTC_DATA_ATTR int iPrevWakeTime; // total wake time of the last cycle (for statistics collection)
extern RTC_DATA_ATTR bool
  bUsedCachedImage; // if the last image displayed was read from cache (for statistics collection)
#ifdef SENSOR_SDA
extern int lastCO2, lastSCDTemp, lastTemp, lastSCDHumid, lastHumid, lastPressure, lastType, lastTime;
const char *szDevices[] = {"None",    "AHT20",  "BMP180",  "BME280", "BMP388", "SHT3X",
                           "HDC1080", "HTS221", "MCP9808", "BME68x", "SHTC3"};
const char *szMakers[] = {"None", "ASAIR",   "Bosch",     "Bosch", "Bosch",    "Sensirion",
                          "TI",   "STMicro", "MicroChip", "Bosch", "Sensirion"};
#endif // SENSOR_SDA

HttpHeaderList buildDisplayRequestHeaders(ApiDisplayInputs &inputs) {
  HttpHeaderList headers = buildDisplayHeaders(inputs);
#ifdef TRMNL_OTA_RELEASE
  headers.push_back({"FW-OTA", TRMNL_OTA_ID});
#endif

  char *szTemp;
  if (sensor().buildSensorsHeader(&szTemp)) {
    headers.push_back({"SENSORS", szTemp});
    free(szTemp);
  } else {
    Log_info("%s [%d] Sensor data not available", __FILE__, __LINE__);
  }

  return headers;
}

ApiDisplayResult fetchApiDisplay(ApiDisplayInputs &apiDisplayInputs) {
  HttpRetryRequestConfig config;
  config.url = apiDisplayInputs.baseUrl + "/api/display";
  config.apiBaseUrl = apiDisplayInputs.baseUrl;
  config.headers = buildDisplayRequestHeaders(apiDisplayInputs);

  // Retries, redirects and transport selection (Wi-Fi vs. TRMNL X modem) live in HttpRetryRequest.
  HttpRetryRequest request(config);
  https_request_err_e err = request.execute();
  if (err != HTTPS_NO_ERR) {
    return ApiDisplayResult{.error = err, .response = {}, .error_detail = request.errorDetail(), .received = false};
  }

  String payload = request.bodyAsString();
  Log_info("Content size: %" PRIu32, request.bodySize());
  Log_info("Free heap size: %" PRIu32, ESP.getMaxAllocHeap());
  Log_info("Payload - %s", payload.c_str());

  auto apiResponse = parseResponse_apiDisplay(payload);

  if (apiResponse.outcome == ApiDisplayOutcome::DeserializationError) {
    return ApiDisplayResult{
        .error = https_request_err_e::HTTPS_JSON_PARSING_ERR,
        .response = {},
        .error_detail = "JSON parse failed with error: " + apiResponse.error_detail,
        .received = false};
  }
#ifdef TRMNL_LOCAL_SERVER
  bool authenticatedUpdate = false;
#ifdef TRMNL_OTA_RELEASE
  authenticatedUpdate = trustedUpdate(apiResponse, apiDisplayInputs.baseUrl);
#endif
  if (!restrictLocalDisplayResponse(apiResponse, authenticatedUpdate)) {
    return ApiDisplayResult{
        .error = HTTPS_RESPONSE_CODE_INVALID,
        .response = {},
        .error_detail = "Local server reported a display error",
        .received = false};
  }
#endif
  return ApiDisplayResult{
      .error = https_request_err_e::HTTPS_NO_ERR, .response = apiResponse, .error_detail = "", .received = true};
}
