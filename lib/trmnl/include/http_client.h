#pragma once

#include <Arduino.h>
#include <HTTPClient.h>
#include <WiFiClient.h>
#include <WiFiClientSecure.h>
#include <trmnl_log.h>

#include "api-client/request_headers.h"
#include "dns_guarded_clients.h"
#include "resumable_wifi_client_secure.h"

// Error codes for the HTTP utilities - using distinct values to avoid overlap
enum HttpError {
  HTTPCLIENT_SUCCESS = 100,
  HTTPCLIENT_WIFICLIENT_ERROR = 101, // Failed to create client
  HTTPCLIENT_HTTPCLIENT_ERROR = 102  // Failed to connect
};

uint32_t downloadStream(WiFiClient *stream, int content_size, uint8_t *buffer);

/**
 * @brief Higher-order function that sets up WiFiClient and HTTPClient, then runs a callback
 * @param url The initial URL to connect to
 * @param callback Function to call with the HTTPClient pointer and error code
 * @return The value returned by the callback
 */
template <typename Callback, typename ReturnType = decltype(std::declval<Callback>()(nullptr, (HttpError)0))>
ReturnType withHttp(const String &url, Callback callback, bool resumable = false) {
  Log_info("==== withHttp() %s", url.c_str());

  bool isHttps = (url.indexOf("https://") != -1);
  bool isTrmnlApi = (url.indexOf("https://trmnl.app") != -1);

  // Conditionally allocate only the client we need
  WiFiClient *client = nullptr;

  if (isHttps) {
    WiFiClientSecure *secureClient;
    if (resumable && isTrmnlApi) {
      secureClient = new ResumableWiFiClientSecure(); // trmnl.app only: resume the TLS session across deep sleep
    } else {
      secureClient = new DnsGuardedWiFiClientSecure();
    }
    secureClient->setInsecure();
    client = secureClient;
  } else {
    client = new DnsGuardedWiFiClient();
  }

  // Check if client creation succeeded
  if (!client) {
    return callback(nullptr, HTTPCLIENT_WIFICLIENT_ERROR);
  }

  ReturnType result;
  { // Add a scoping block for HTTPClient https to make sure it is destroyed before WiFiClientSecure *client is

    HTTPClient https;
    if (https.begin(*client, url)) {
      https.setReuse(false);  // Disable keep-alive to ensure connection closes properly
      result = callback(&https, HTTPCLIENT_SUCCESS);
      https.end();
    } else {
      result = callback(nullptr, HTTPCLIENT_HTTPCLIENT_ERROR);
    }
  }
  client->stop();  // Explicitly close TCP socket before deleting
  delete client;

  return result;
}

/**
 * @brief Apply a list of request headers to an HTTPClient (Wi-Fi path).
 *
 * The header list is built by the transport-agnostic builders in
 * request_headers.h; this is the HTTPClient adapter for it.
 */
void applyHeaders(HTTPClient &https, const HttpHeaderList &headers);

/**
 * @brief HTTPClient::begin(url) for a 307/308 hop.
 *
 * Redirects call begin(url) without the withHttp() client, so HTTPClient builds
 * a stock WiFiClient / WiFiClientSecure. Refuse the hop when DNS answers 0.0.0.0
 * so that stock client never waits on the sinkhole address.
 */
bool httpBeginUrl(HTTPClient &https, const String &url);