#include <home_assistant.h>

#ifdef BOARD_TRMNL_X

#include <HTTPClient.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <WifiCaptive.h>
#include <globals.h>
#include <modem.h>
#include <trmnl_log.h>

#define HOME_ASSISTANT_TIMEOUT_MS 5000

static webhook_t pending_webhook;
static bool has_pending_webhook = false;

void home_assistant_queue(const webhook_t *webhook) {
  pending_webhook = *webhook;
  has_pending_webhook = true;
}

// The URL isn't logged: its webhook ID works like a password
bool home_assistant_send_pending(void) {
  if (!has_pending_webhook) return false;
  has_pending_webhook = false;
  const char *name = pending_webhook.name;

  // On 5 GHz the network is behind the C5 modem
  if (g_modem && WifiCaptivePortal.getLastCredentials().is5GHz) {
    // The webhook ignores the body, but the modem is given one to send
    if (g_modem->httpPost(pending_webhook.url, "source=trmnl")) {
      Log_info("Home Assistant: '%s' sent via modem", name);
    } else {
      Log_error("Home Assistant: '%s' failed via modem", name);
    }
    return true;
  }

  if (WiFi.status() != WL_CONNECTED) {
    Log_error("Home Assistant: '%s' not sent, WiFi not connected", name);
    return true;
  }

  // https is encrypted but the certificate isn't checked: local servers are often self-signed.
  // Declared before http, which uses the client until it is destroyed.
  WiFiClient plain_client;
  WiFiClientSecure secure_client;
  secure_client.setInsecure();
  const bool is_https = strncmp(pending_webhook.url, "https://", 8) == 0;

  HTTPClient http;
  http.setConnectTimeout(HOME_ASSISTANT_TIMEOUT_MS);
  http.setTimeout(HOME_ASSISTANT_TIMEOUT_MS);
  if (!http.begin(is_https ? secure_client : plain_client, pending_webhook.url)) {
    Log_error("Home Assistant: '%s' has an invalid URL", name);
    return true;
  }
  const int code = http.POST("");
  if (code == HTTP_CODE_OK) {
    Log_info("Home Assistant: '%s' sent", name);
  } else {
    Log_error("Home Assistant: '%s' failed (%d)", name, code);
  }
  http.end();
  return true;
}

#endif // BOARD_TRMNL_X
