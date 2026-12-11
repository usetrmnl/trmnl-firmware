#include <log_upload_policy.h>

#if TRMNL_LOG_UPLOADS
#include <WiFi.h>
#include <api-client/request_headers.h>
#include <api_request_serialization.h>
#include <device_id.h>
#include <http_utils.h>
#include <memory>
#include <stdio.h>
#include <wifi_network.h>

#include "api-client/submit_log.h"

#ifdef BOARD_TRMNL_X
#include <globals.h>
#include <modem.h>
#endif

#include "http_client.h"
#include "trmnl_log.h"

bool submitLogToApi(LogApiInput &input, const char *api_url) {
  String payload = serializeApiLogRequest(input.log_buffer);
  if (!payload) { // out of memory leaves it without a buffer, and logging a null string crashes
    Log_error_serial("No memory for the log payload");
    return false;
  }
  Log_info("[HTTPS] begin /api/log ...");

  String new_url(api_url);
  if (!new_url.concat("/api/log") || !isSameOrigin(new_url, api_url)) return false;
  constexpr uint32_t timeoutMs = 15000;

#ifdef BOARD_TRMNL_X
  if (usesModemNetwork()) {
    Log_info("[MODEM] POST /api/log ...");
    return g_modem->httpPost(new_url, payload, formatHeaders(buildLogHeaders({device_mac_address(), input.api_key})));
  }
#endif

  return withHttp(
    new_url,
    [&](HTTPClient *httpsPointer, HttpError errorCode) -> bool {
      if (errorCode != HttpError::HTTPCLIENT_SUCCESS || !httpsPointer) {
        Log_error_serial("[HTTPS] Unable to connect");
        return false;
      }

      Log_info("[HTTPS] POST...");

      HTTPClient &https = *httpsPointer;

      applyHeaders(https, buildLogHeaders({device_mac_address(), input.api_key}));

      https.setTimeout(timeoutMs);
      https.setConnectTimeout(timeoutMs);

      // Replay the body only on a same-origin redirect.
      int httpCode = https.POST(payload);
      if (httpCode == HTTP_CODE_PERMANENT_REDIRECT || httpCode == HTTP_CODE_TEMPORARY_REDIRECT) {
        const String location = https.getLocation();
        if (location.isEmpty() || location.startsWith("//")) return false;
        const String redirectUrl = resolveRedirectLocation(location, httpOriginOf(new_url));
        if (!isSameOrigin(redirectUrl, api_url)) return false;
        https.end();
        if (!https.begin(redirectUrl)) return false;
        https.setReuse(false);
        applyHeaders(https, buildLogHeaders({device_mac_address(), input.api_key}));

        https.setTimeout(timeoutMs);
        https.setConnectTimeout(timeoutMs);
        httpCode = https.POST(payload);
      }

      // Keep the batch for another wake unless the server accepted it.
      if (httpCode < 0) {
        Log_error_serial("[HTTPS] POST... failed, error: %d %s", httpCode, https.errorToString(httpCode).c_str());
        return false;
      } else if (httpCode < 200 || httpCode >= 300) {
        Log_error_serial("[HTTPS] POST... failed, returned HTTP code unknown: %d %s", httpCode,
                         https.errorToString(httpCode).c_str());
        return false;
      }

      Log_info("[HTTPS] POST OK, code: %d", httpCode);

      return true;
    },
    /*resumable=*/true);
}
#endif
