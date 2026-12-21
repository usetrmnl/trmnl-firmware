#include "api-client/submit_log.h"

#include <WiFi.h>
#include <api-client/request_headers.h>
#include <api_request_serialization.h>
#include <device_id.h>
#include <memory>
#include <stdio.h>
#include <wifi_network.h>

#ifdef BOARD_TRMNL_X
#include <globals.h>
#include <modem.h>
#endif

#include "http_client.h"
#include "trmnl_log.h"

bool submitLogToApi(LogApiInput &input, const char *api_url) {
  String payload = serializeApiLogRequest(input.log_buffer);
  if (!payload) { // out of memory leaves it without a buffer, and logging a null string crashes
    Log_error("No memory for the log payload");
    return false;
  }
  Log_info("[HTTPS] begin /api/log ...");

  char new_url[200];
  strcpy(new_url, api_url);
  strcat(new_url, "/api/log");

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
        Log_error("[HTTPS] Unable to connect");
        return false;
      }

      Log_info("[HTTPS] POST...");

      HTTPClient &https = *httpsPointer;

      applyHeaders(https, buildLogHeaders({device_mac_address(), input.api_key}));

      https.setTimeout(15000);
      https.setConnectTimeout(15000);

      Log_info("Send log - |%s|", payload.c_str());

                    // start connection and send HTTP header
      int httpCode = https.POST(payload);
      if (httpCode == HTTP_CODE_PERMANENT_REDIRECT || httpCode == HTTP_CODE_TEMPORARY_REDIRECT) {
        String location = https.getLocation();
        https.end();
        String redirectUrl =
          (location.startsWith("http://") || location.startsWith("https://")) ? location : (String(api_url) + location);
        httpBeginUrl(https, redirectUrl);
        https.setReuse(false);
        applyHeaders(https, buildLogHeaders({device_mac_address(), input.api_key}));

        https.setTimeout(15000);
        https.setConnectTimeout(15000);
        httpCode = https.POST(payload);
      }

                    // httpCode will be negative on error
      if (httpCode < 0) {
        Log_error("[HTTPS] POST... failed, error: %d %s", httpCode, https.errorToString(httpCode).c_str());
        return false;
      } else if (httpCode != HTTP_CODE_OK && httpCode != HTTP_CODE_MOVED_PERMANENTLY &&
                 httpCode != HTTP_CODE_NO_CONTENT) {
        Log_error("[HTTPS] POST... failed, returned HTTP code unknown: %d %s", httpCode,
                  https.errorToString(httpCode).c_str());
        return false;
      }

                    // HTTP header has been send and Server response header has been handled
      Log_info("[HTTPS] POST OK, code: %d", httpCode);

      return true;
    },
    /*resumable=*/true);
}
