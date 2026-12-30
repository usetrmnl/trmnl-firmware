#include "WifiCaptive.h"

#include <WiFi.h>
#include <esp_mac.h>
#include <trmnl_log.h>
#include <wifi_auth.h>
#define _NO_DEV_CONFIG_
#define UWORD uint16_t

#include "../../../include/display.h"
#include "../../../include/power.h"
#include "WebServer.h"
#include "connect.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include "wifi-helpers.h"
void goToSleep(void);
void saveShipmentStarted(void);
void showMessageWithLogo(MSG message_type);
// 15 minute timeout to prevent dead batteries
#define PORTAL_TIMEOUT (15 * 60 * 1000)

ESP_EVENT_DEFINE_BASE(WIFI_CAPTIVE_FLUSH_EVENT);

static bool apStarted() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return WiFi.AP.started();
#else
  return (WiFi.getStatusBits() & AP_STARTED_BIT) != 0;
#endif
}

// Waits for the AP start or stop to reach Arduino, then for the default event
// loop to finish every handler queued before now, including ESP-IDF's own netif
// handler for that start or stop event.
static bool waitForApStarted(bool started, uint32_t timeout_ms) {
  uint32_t start = millis();
  while (apStarted() != started) {
    if (millis() - start > timeout_ms) {
      return false;
    }
    delay(10);
  }

  SemaphoreHandle_t done = xSemaphoreCreateBinary();
  if (done == NULL) {
    return false;
  }
  esp_event_handler_instance_t instance;
  esp_err_t err = esp_event_handler_instance_register(
    WIFI_CAPTIVE_FLUSH_EVENT, 0,
    [](void *arg, esp_event_base_t, int32_t, void *) { xSemaphoreGive(static_cast<SemaphoreHandle_t>(arg)); }, done,
    &instance);
  bool flushed = false;
  if (err == ESP_OK) {
    if (esp_event_post(WIFI_CAPTIVE_FLUSH_EVENT, 0, NULL, 0, pdMS_TO_TICKS(timeout_ms)) == ESP_OK) {
      flushed = xSemaphoreTake(done, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
    }
    esp_event_handler_instance_unregister(WIFI_CAPTIVE_FLUSH_EVENT, 0, instance);
  }
  vSemaphoreDelete(done);
  return flushed;
}

// Restarts the Wi-Fi driver in AP mode with AMPDU RX disabled, which fixes
// captive portal connections from some Android phones.
//
// Each start and stop must be fully handled before the next step. If
// esp_wifi_stop() runs while WIFI_EVENT_AP_START is still queued, ESP-IDF's
// handler for it fails with ESP_ERR_WIFI_STOP_STATE (12308, "netstack cb reg
// failed") and the AP has no network stack.
static void restartApWithoutAmpduRx() {
  if (!waitForApStarted(true, 1000)) {
    Log_error("WiFi: AP did not start before the AMPDU RX restart");
  }

  esp_err_t err = esp_wifi_stop();
  if (err != ESP_OK) {
    Log_error("WiFi: esp_wifi_stop failed: %s", esp_err_to_name(err));
    return;
  }
  if (!waitForApStarted(false, 1000)) {
    Log_error("WiFi: AP did not stop before the AMPDU RX restart");
  }

  err = esp_wifi_deinit();
  if (err != ESP_OK) {
    Log_error("WiFi: esp_wifi_deinit failed: %s", esp_err_to_name(err));
    esp_wifi_start();
    return;
  }

  wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
  config.ampdu_rx_enable = false;
  err = esp_wifi_init(&config);
  if (err != ESP_OK) {
    Log_error("WiFi: esp_wifi_init without AMPDU RX failed: %s", esp_err_to_name(err));
    return;
  }
  esp_wifi_set_mode(WIFI_MODE_AP);
  err = esp_wifi_start();
  if (err != ESP_OK) {
    Log_error("WiFi: esp_wifi_start without AMPDU RX failed: %s", esp_err_to_name(err));
    return;
  }
  if (!waitForApStarted(true, 1000)) {
    Log_error("WiFi: AP did not restart without AMPDU RX");
  }
}

void WifiCaptive::setUpDNSServer(DNSServer &dnsServer, const IPAddress &localIP) {
  dnsServer.setTTL(3600);
  dnsServer.start(53, "*", localIP);
}

String WifiCaptive::getAPSSID() {
  // Not ESP.getEfuseMac(): on the ESP32-C5 it answers an 8-byte EUI-64, with FF:FE in the middle
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  char macSuffix[7];
  snprintf(macSuffix, sizeof(macSuffix), "%02X%02X%02X", mac[3], mac[4], mac[5]);
  return String(WIFI_SSID) + "-" + String(macSuffix);
}

bool WifiCaptive::startPortal() {
  _dnsServer = new DNSServer();
  _server = new AsyncWebServer(80);
  _connectionState = WifiConnectionState::Idle;
  _exitRequested = false;

  // A join that failed on the main chip restarted the device to get here: its outcome is kept for
  // the settings page, which shows why nothing was saved
  {
    Preferences preferences;
    preferences.begin("wificaptive", false);
    if (preferences.isKey(WIFI_PORTAL_FAILURE_KEY)) {
      uint8_t failure = preferences.getUChar(WIFI_PORTAL_FAILURE_KEY, (uint8_t)WifiConnectionState::Failed);
      preferences.remove(WIFI_PORTAL_FAILURE_KEY);
      if (failure == (uint8_t)WifiConnectionState::AuthenticationFailed ||
          failure == (uint8_t)WifiConnectionState::NetworkNotFound) {
        _connectionState = (WifiConnectionState)failure;
      } else {
        _connectionState = WifiConnectionState::Failed;
      }
    }
    preferences.end();
  }

  // Opened with networks saved (settings, or adding a network): the restart after a failed join
  // must come back here rather than join a saved network
  if (isSaved()) requestPortal();

    // Set the WiFi mode to access point and station
  WiFi.mode(WIFI_MODE_AP);

  restartApWithoutAmpduRx();

    // Define the subnet mask for the WiFi network
  const IPAddress subnetMask(255, 255, 255, 0);
  const IPAddress localIP(4, 3, 2, 1);
  const IPAddress gatewayIP(4, 3, 2, 1);

  WiFi.disconnect();
  delay(50);

    // Configure the soft access point with a specific IP and subnet mask
  WiFi.softAPConfig(localIP, gatewayIP, subnetMask);
  delay(50);

  String SSID = getAPSSID();

    // Start the soft access point with the given ssid, password, channel, max number of clients
  WiFi.softAP(SSID.c_str(), WIFI_PASSWORD, WIFI_CHANNEL, 0, MAX_CLIENTS);
  delay(50);

    // configure DSN and WEB server
  setUpDNSServer(*_dnsServer, localIP);

  WifiOperationCallbacks callbacks = {
      .resetSettings =
        [this]() {
          resetSettings();
          if (_resetcallback != NULL) {
            _resetcallback(); // @CALLBACK
          }
        },
      .setConnectionCredentials =
        [this](const WifiCredentials credentials, const String api_server, bool api_server_given, const String band) {
          _ssid = credentials.ssid;
          _password = credentials.pswd;
          _band = band;
          _api_server = api_server;
          _api_server_given = api_server_given;
          _enterprise_credentials = credentials;
          _connectionRequestedAt = millis();
          _connectionState = WifiConnectionState::Connecting;
        },
      .getConnectionState =
        [this]() {
          // A failure is reported once: the page shows it, and a later reload starts clean
          WifiConnectionState state = _connectionState.load();
          if (state != WifiConnectionState::Idle && state != WifiConnectionState::Connecting &&
              state != WifiConnectionState::Connected) {
            _connectionState.compare_exchange_strong(state, WifiConnectionState::Idle);
          }
          return state;
        },
      .getAnnotatedNetworks =
        [this](bool runScan) {
          if (!_networks.empty()) {
            std::vector<WifiNetwork> result;
            for (auto &n : _networks) {
              bool saved = false;
              for (int i = 0; i < WIFI_MAX_SAVED_CREDS; i++)
                if (_savedWifis[i].ssid == n.ssid) {
                  saved = true;
                  break;
                }
              result.push_back({n.ssid, n.rssi, n.open, saved, n.is5GHz, n.enterprise});
            }
            return result;
          }
            // Warning: DO NOT USE true on this function in an async context!
          std::vector<WifiNetwork> uniqueNetworks = getScannedUniqueNetworks(false);
          std::vector<WifiNetwork> combinedNetworks = combineNetworks(uniqueNetworks, _savedWifis);
          return combinedNetworks;
        },
      .isNetworkListReady =
        [this]() {
          if (!_networks.empty()) return true;
          int n = WiFi.scanComplete();
          return n >= 0;
        },
      .forceRescan =
        [this]() {
#ifdef BOARD_TRMNL_X
          if (_modemScanCallback) {
            _networks = _modemScanCallback();
            return;
          }
#endif
          WiFi.scanDelete();
          WiFi.scanNetworks(true);
        },
      .requestExit =
        [this]() {
          if (!isSaved()) return false; // nothing to go back to: stay in setup mode
          _connectionRequestedAt = millis();
          _exitRequested = true;
          return true;
        }};

#ifdef BOARD_TRMNL_X
  setUpWebserver(*_server, localIP, callbacks, _modemMac);
#else
  setUpWebserver(*_server, localIP, callbacks);
#endif

    // begin serving
  _server->begin();

    // Start async WiFi scan only when no external network list is provided
  if (_networks.empty()) {
#ifdef CONFIG_IDF_TARGET_ESP32C5
    // Enable 5GHz network scan
    WiFi.setBandMode(WIFI_BAND_MODE_AUTO);
#endif
    WiFi.scanNetworks(true);
  }

  readWifiCredentials();

  bool succesfullyConnected = false;
  bool connected_via_modem = false;
  bool exited = false;
  long lTime = millis();
    // wait until SSID is provided
  while ((millis() - lTime) < PORTAL_TIMEOUT) // keep CaptivePortal active for a maximum of 15 minutes
  {
    _dnsServer->processNextRequest();

    if (_tickCallback) _tickCallback();

    if (_exitRequested.load()) {
      // "Done" on the settings page: give the /exit response time to reach the browser
      if ((uint32_t)(millis() - _connectionRequestedAt.load()) < 1000) {
        delay(DNS_INTERVAL);
        continue;
      }
      exited = true;
      break;
    }

    if (_connectionState.load() != WifiConnectionState::Connecting) {
      delay(DNS_INTERVAL);
    } else if ((uint32_t)(millis() - _connectionRequestedAt.load()) < 1000) {
      // Give the /connect response time to reach the browser before the STA
      // radio changes channel and may briefly disconnect captive-portal clients.
      delay(DNS_INTERVAL);
    } else {
            // use enterprise credentials if available, otherwise use basic credentials
            // Always start with _enterprise_credentials to preserve static IP settings
      WifiCredentials credentials = _enterprise_credentials;
      if (!credentials.isEnterprise) {
                // For non-enterprise, ensure basic fields are set
        credentials.ssid = _ssid;
        credentials.pswd = _password;
      }
      Log_info("Connecting with static IP: %s, IP: %s", credentials.useStaticIP ? "yes" : "no",
               credentials.staticIP.c_str());

            // Honor an explicit band choice from the portal; fallback to prioritizing 5 GHz
      if (_band == "5GHz") {
        credentials.is5GHz = true;
      } else if (_band == "2.4GHz") {
        credentials.is5GHz = false;
      } else {
        for (auto &n : _networks) {
          if (n.ssid == credentials.ssid) {
            credentials.is5GHz = n.is5GHz;
            break;
          }
        }
      }

      bool res = false;
      WifiConnectionState failureState = WifiConnectionState::Failed;
      if (credentials.is5GHz && !credentials.isEnterprise && _modemConnectCallback) {
        res = _modemConnectCallback(credentials.ssid, credentials.pswd);
        if (res) connected_via_modem = true;
      } else {
        auto result = initiateConnectionAndWaitForOutcome(credentials);
        res = result.status == WL_CONNECTED;
        if (!res) failureState = classifyConnectionFailure(result);
        if (!res) {
          // The main chip dropped the portal AP to try this network, so restart to avoid leaving the device stuck
          Log_info("Connection failed, restarting device to bring the portal back up");
          Preferences preferences;
          preferences.begin("wificaptive", false);
          preferences.putUChar(WIFI_PORTAL_FAILURE_KEY, (uint8_t)failureState);
          preferences.end();
          ESP.restart();
        }
      }

      if (res) {
        _connectionState = WifiConnectionState::Connected;
        saveWifiCredentials(credentials);
        if (_api_server_given) saveApiServer(_api_server);
        succesfullyConnected = true;
        break;
      } else {
        _connectionState = failureState;
        WiFi.disconnect();
        WiFi.enableSTA(false);
      }
    }
  }

  // SSID provided, stop server
  WiFi.scanDelete();
  WiFi.softAPdisconnect(true);
  delay(1000);

  if (succesfullyConnected && !connected_via_modem) {
    auto status = WiFi.status();
    if (status != WL_CONNECTED) {
      Log_info("Not connected after AP disconnect");
      WiFi.mode(WIFI_STA);
      // Always start with _enterprise_credentials to preserve static IP settings
      WifiCredentials credentials = _enterprise_credentials;
      if (!credentials.isEnterprise) {
        // For non-enterprise, ensure basic fields are set
        credentials.ssid = _ssid;
        credentials.pswd = _password;
      }
      Log_info("Reconnecting with static IP: %s, IP: %s", credentials.useStaticIP ? "yes" : "no",
               credentials.staticIP.c_str());
      auto result = initiateConnectionAndWaitForOutcome(credentials);
      status = result.status;
    }
  }

  _ssid = "";
  _password = "";
  _band = "";
  _enterprise_credentials = WifiCredentials{};

  // stop dsn
  _dnsServer->stop();
  delete _dnsServer;
  _dnsServer = nullptr;

  // stop server
  _server->end();
  delete _server;
  _server = nullptr;

  // The portal is done with, however it ended (a failed join restarts above, with the request kept)
  clearPortalRequest();

  // Closed from the settings page, or left alone, with networks saved: start over and join one of them
  if (!succesfullyConnected && (exited || isSaved())) {
    Log_info("Portal %s, restarting to use the saved networks", exited ? "closed" : "timed out");
    ESP.restart();
  }

  // Take different action for timeout (go to sleep)
  if (!succesfullyConnected) {
#ifdef BOARD_TRMNL_X
    if (power().usbStatus() == UsbStatus::CONNECTED) {
      showMessageWithLogo(READY_TO_SHIP);
      while (power().usbStatus() == UsbStatus::CONNECTED) {
        Serial.println("USB power still detected, waiting...");
        delay(2000);
      }
    }
    showMessageWithLogo(SHIPPING_MODE);
    saveShipmentStarted();
    enter_shipment_sleep();
#else
    showMessageWithLogo(CAPTIVE_WIFI_TIMEOUT);
    goToSleep();
#endif
  }
  return succesfullyConnected;
}

WifiConnectionState WifiCaptive::classifyConnectionFailure(const WifiConnectionResult &result) {
  switch (result.eventData.disconnectReason) {
  case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
  case WIFI_REASON_802_1X_AUTH_FAILED:
  case WIFI_REASON_AUTH_FAIL:
  case WIFI_REASON_HANDSHAKE_TIMEOUT:
    return WifiConnectionState::AuthenticationFailed;
  case WIFI_REASON_NO_AP_FOUND:
    return WifiConnectionState::NetworkNotFound;
  default:
    return WifiConnectionState::Failed;
  }
}

void WifiCaptive::resetSettings() {
  Log_info("Resetting WiFi settings");

  Preferences preferences;
  preferences.begin("wificaptive", false);
  preferences.remove(WIFI_LAST_INDEX);
  preferences.remove(WIFI_PORTAL_REQUEST_KEY);
  preferences.remove(WIFI_PORTAL_FAILURE_KEY);
  for (int i = 0; i < WIFI_MAX_SAVED_CREDS; i++) {
    preferences.remove(WIFI_SSID_KEY(i));
    preferences.remove(WIFI_PSWD_KEY(i));
    preferences.remove(WIFI_5GHZ_KEY(i));
    preferences.remove(WIFI_ENT_KEY(i));
    preferences.remove(WIFI_USERNAME_KEY(i));
    preferences.remove(WIFI_IDENTITY_KEY(i));
    // Remove static IP settings
    preferences.remove(WIFI_USE_STATIC_KEY(i));
    preferences.remove(WIFI_STATIC_IP_KEY(i));
    preferences.remove(WIFI_STATIC_GW_KEY(i));
    preferences.remove(WIFI_STATIC_SN_KEY(i));
    preferences.remove(WIFI_STATIC_DNS1_KEY(i));
    preferences.remove(WIFI_STATIC_DNS2_KEY(i));
  }
  preferences.end();

  for (int i = 0; i < WIFI_MAX_SAVED_CREDS; i++) {
    _savedWifis[i] = WifiCredentials{};
  }

  // Clean up any WPA2 Enterprise state
  disableWpa2Enterprise();

  WiFi.disconnect(false, true);
  WiFi.eraseAP();
}

wl_status_t WifiCaptive::connect(const WifiCredentials credentials) {
  wl_status_t connRes = WL_NO_SSID_AVAIL;

  if (credentials.ssid != "") {
    WiFi.enableSTA(true);

    auto result = initiateConnectionAndWaitForOutcome(credentials);
    connRes = result.status;
  }

  return connRes;
}

void WifiCaptive::setResetSettingsCallback(std::function<void()> func) { _resetcallback = func; }

void WifiCaptive::setPortalTickCallback(std::function<void()> func) { _tickCallback = func; }

void WifiCaptive::setHostname(const String &hostname) { _hostname = hostname; }

String WifiCaptive::getHostname() { return _hostname; }

bool WifiCaptive::isSaved() {
  readWifiCredentials();
  return _savedWifis[0].ssid != "";
}

// getString() logs an error for a missing key, and each error line blocks on the UART for several
// ms. Slots saved by older firmware may lack the newer keys.
static String readStringIfPresent(Preferences &preferences, const char *key) {
  if (!preferences.isKey(key)) return String();
  return preferences.getString(key, "");
}

void WifiCaptive::readWifiCredentials() {
  Preferences preferences;
  preferences.begin("wificaptive", true);

  // Empty slots have no keys (writeWifiCredentials() removes them)
  for (int i = 0; i < WIFI_MAX_SAVED_CREDS; i++) {
    if (!preferences.isKey(WIFI_SSID_KEY(i))) {
      _savedWifis[i] = WifiCredentials{};
      continue;
    }
    _savedWifis[i].ssid = preferences.getString(WIFI_SSID_KEY(i), "");
    _savedWifis[i].pswd = readStringIfPresent(preferences, WIFI_PSWD_KEY(i));
    _savedWifis[i].is5GHz = preferences.getBool(WIFI_5GHZ_KEY(i), false);
    _savedWifis[i].isEnterprise = preferences.getBool(WIFI_ENT_KEY(i), false);
    _savedWifis[i].username = readStringIfPresent(preferences, WIFI_USERNAME_KEY(i));
    _savedWifis[i].identity = readStringIfPresent(preferences, WIFI_IDENTITY_KEY(i));
    // Load static IP settings
    _savedWifis[i].useStaticIP = preferences.getBool(WIFI_USE_STATIC_KEY(i), false);
    _savedWifis[i].staticIP = readStringIfPresent(preferences, WIFI_STATIC_IP_KEY(i));
    _savedWifis[i].gateway = readStringIfPresent(preferences, WIFI_STATIC_GW_KEY(i));
    _savedWifis[i].subnet = readStringIfPresent(preferences, WIFI_STATIC_SN_KEY(i));
    _savedWifis[i].dns1 = readStringIfPresent(preferences, WIFI_STATIC_DNS1_KEY(i));
    _savedWifis[i].dns2 = readStringIfPresent(preferences, WIFI_STATIC_DNS2_KEY(i));
  }

  int idx = preferences.getInt(WIFI_LAST_INDEX, 0);
  if (idx < 0 || idx >= WIFI_MAX_SAVED_CREDS || _savedWifis[idx].ssid.isEmpty()) idx = 0;
  _lastIndex = idx;

  preferences.end();
}

void WifiCaptive::requestPortal() {
  Preferences preferences;
  preferences.begin("wificaptive", false);
  if (!preferences.getBool(WIFI_PORTAL_REQUEST_KEY, false)) preferences.putBool(WIFI_PORTAL_REQUEST_KEY, true);
  preferences.end();
}

void WifiCaptive::clearPortalRequest() {
  Preferences preferences;
  preferences.begin("wificaptive", false);
  if (preferences.isKey(WIFI_PORTAL_REQUEST_KEY)) preferences.remove(WIFI_PORTAL_REQUEST_KEY);
  preferences.end();
}

bool WifiCaptive::isPortalNeeded() {
  if (!isSaved()) return true;
  Preferences preferences;
  preferences.begin("wificaptive", true);
  bool requested = preferences.getBool(WIFI_PORTAL_REQUEST_KEY, false);
  preferences.end();
  return requested;
}

static bool sameWifiCredentials(const WifiCredentials &a, const WifiCredentials &b) {
  return a.ssid == b.ssid && a.pswd == b.pswd && a.is5GHz == b.is5GHz && a.isEnterprise == b.isEnterprise &&
         a.username == b.username && a.identity == b.identity && a.useStaticIP == b.useStaticIP &&
         a.staticIP == b.staticIP && a.gateway == b.gateway && a.subnet == b.subnet && a.dns1 == b.dns1 &&
         a.dns2 == b.dns2;
}

void WifiCaptive::saveWifiCredentials(const WifiCredentials credentials) {
  Log_info("Saving wifi credentials: %s (Enterprise: %s)", credentials.ssid.c_str(),
           credentials.isEnterprise ? "yes" : "no");
  if (credentials.ssid.isEmpty()) return;

  readWifiCredentials();

  // A network is saved once per band: saving it again updates its password and options
  int existing = -1;
  for (int i = 0; i < WIFI_MAX_SAVED_CREDS; i++) {
    if (_savedWifis[i].ssid.isEmpty()) continue;
    if (existing < 0 && _savedWifis[i].ssid == credentials.ssid && _savedWifis[i].is5GHz == credentials.is5GHz) {
      existing = i;
    }
  }

  if (existing >= 0 && sameWifiCredentials(_savedWifis[existing], credentials)) {
    Log_info("Duplicate %s network found, not saving", credentials.isEnterprise ? "enterprise" : "regular");
    if (_lastIndex != existing) saveLastUsedWifiIndex(existing);
    return;
  }

  // Joined: it goes to the front, the ones before its old slot (or all, dropping the oldest) move back
  int from = existing >= 0 ? existing : WIFI_MAX_SAVED_CREDS - 1;
  for (int i = from; i > 0; i--) {
    _savedWifis[i] = _savedWifis[i - 1];
  }
  _savedWifis[0] = credentials;
  _lastIndex = 0;
  writeWifiCredentials();
}

bool WifiCaptive::forgetWifiCredentials(int index, const String &ssid) {
  readWifiCredentials();
  if (index < 0 || index >= WIFI_MAX_SAVED_CREDS || ssid.isEmpty() || _savedWifis[index].ssid != ssid) {
    return false;
  }

  Log_info("Forgetting wifi credentials: %s", ssid.c_str());
  // The saved networks stay packed from slot 0 (isSaved() looks at the first one)
  for (int i = index; i < WIFI_MAX_SAVED_CREDS - 1; i++) {
    _savedWifis[i] = _savedWifis[i + 1];
  }
  _savedWifis[WIFI_MAX_SAVED_CREDS - 1] = WifiCredentials{};

  if (_lastIndex == index) {
    _lastIndex = 0;
  } else if (_lastIndex > index) {
    _lastIndex--;
  }
  writeWifiCredentials();
  return true;
}

int WifiCaptive::getSavedCredentials(std::vector<WifiCredentials> &out) {
  readWifiCredentials();
  out.clear();
  for (int i = 0; i < WIFI_MAX_SAVED_CREDS; i++) {
    if (!_savedWifis[i].ssid.isEmpty()) out.push_back(_savedWifis[i]);
  }
  return _lastIndex;
}

// Writes _savedWifis and _lastIndex. An empty slot has no keys at all (checkForSavedCredentials()
// goes by the first slot's SSID key).
void WifiCaptive::writeWifiCredentials() {
  Preferences preferences;
  preferences.begin("wificaptive", false);
  for (int i = 0; i < WIFI_MAX_SAVED_CREDS; i++) {
    if (_savedWifis[i].ssid.isEmpty()) {
      if (!preferences.isKey(WIFI_SSID_KEY(i))) continue;
      preferences.remove(WIFI_SSID_KEY(i));
      preferences.remove(WIFI_PSWD_KEY(i));
      preferences.remove(WIFI_5GHZ_KEY(i));
      preferences.remove(WIFI_ENT_KEY(i));
      preferences.remove(WIFI_USERNAME_KEY(i));
      preferences.remove(WIFI_IDENTITY_KEY(i));
      preferences.remove(WIFI_USE_STATIC_KEY(i));
      preferences.remove(WIFI_STATIC_IP_KEY(i));
      preferences.remove(WIFI_STATIC_GW_KEY(i));
      preferences.remove(WIFI_STATIC_SN_KEY(i));
      preferences.remove(WIFI_STATIC_DNS1_KEY(i));
      preferences.remove(WIFI_STATIC_DNS2_KEY(i));
      continue;
    }
    preferences.putString(WIFI_SSID_KEY(i), _savedWifis[i].ssid);
    preferences.putString(WIFI_PSWD_KEY(i), _savedWifis[i].pswd);
    preferences.putBool(WIFI_5GHZ_KEY(i), _savedWifis[i].is5GHz);
    preferences.putBool(WIFI_ENT_KEY(i), _savedWifis[i].isEnterprise);
    preferences.putString(WIFI_USERNAME_KEY(i), _savedWifis[i].username);
    preferences.putString(WIFI_IDENTITY_KEY(i), _savedWifis[i].identity);
    // Save static IP settings
    preferences.putBool(WIFI_USE_STATIC_KEY(i), _savedWifis[i].useStaticIP);
    preferences.putString(WIFI_STATIC_IP_KEY(i), _savedWifis[i].staticIP);
    preferences.putString(WIFI_STATIC_GW_KEY(i), _savedWifis[i].gateway);
    preferences.putString(WIFI_STATIC_SN_KEY(i), _savedWifis[i].subnet);
    preferences.putString(WIFI_STATIC_DNS1_KEY(i), _savedWifis[i].dns1);
    preferences.putString(WIFI_STATIC_DNS2_KEY(i), _savedWifis[i].dns2);
  }
  preferences.putInt(WIFI_LAST_INDEX, _lastIndex);
  preferences.end();
}

void WifiCaptive::saveLastUsedWifiIndex(int index) {
  Preferences preferences;
  preferences.begin("wificaptive", false);

  // if index is out of bounds, set to 0
  if (index < 0 || index >= WIFI_MAX_SAVED_CREDS) {
    index = 0;
  }

  // if index is greater than the total number of saved wifis, set to 0
  if (index > 0) {
    readWifiCredentials();
    if (_savedWifis[index].ssid == "") {
      index = 0;
    }
  }

  preferences.putInt(WIFI_LAST_INDEX, index);
  preferences.end();
}

int WifiCaptive::readLastUsedWifiIndex() {
  Preferences preferences;
  preferences.begin("wificaptive", true);
  int index = preferences.getInt(WIFI_LAST_INDEX, 0);
  // if index is out of range, return 0
  if (index < 0 || index >= WIFI_MAX_SAVED_CREDS) {
    index = 0;
  }

  // if index is greater than the total number of saved wifis, set to 0
  if (index > 0) {
    readWifiCredentials();
    if (_savedWifis[index].ssid == "") {
      index = 0;
    }
  }
  preferences.end();
  return index;
}

void WifiCaptive::saveApiServer(String url) {
  Preferences preferences;
  preferences.begin("data", false);

  String currentUrl = preferences.getString("api_url", "");
  if (currentUrl != url) {
    Log_info("API server changed, clearing cached credentials to force re-pairing");
    preferences.remove("api_key");
    preferences.remove("friendly_id");
  }

  if (url == "") {
    preferences.remove("api_url"); // falls back to API_BASE_URL
  } else {
    preferences.putString("api_url", url);
  }

  preferences.end();
}

int WifiCaptive::findSavedWifiIndex(const WifiCredentials credentials) {
  for (int i = 0; i < WIFI_MAX_SAVED_CREDS; i++) {
    if (_savedWifis[i].ssid != credentials.ssid || _savedWifis[i].pswd != credentials.pswd ||
        _savedWifis[i].is5GHz != credentials.is5GHz || _savedWifis[i].isEnterprise != credentials.isEnterprise) {
      continue;
    }

    if (credentials.isEnterprise &&
        (_savedWifis[i].username != credentials.username || _savedWifis[i].identity != credentials.identity)) {
      continue;
    }

    return i;
  }

  return -1;
}

std::vector<WifiNetwork> WifiCaptive::getScannedUniqueNetworks(bool runScan) {
  std::vector<WifiNetwork> uniqueWifiNetworks;
  int n = WiFi.scanComplete();
  if (runScan == true) {
#ifdef CONFIG_IDF_TARGET_ESP32C5
    // Enable 5GHz network scan
    Log_info("About to set 2.4+5GHz mode");
    esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO);
    Log_info("after set 5GHz mode");
#endif
    WiFi.scanNetworks(false);
    delay(100);
    int n = WiFi.scanComplete();
    int scanRetries = 0;
    const int maxScanRetries = 3;
    while (n == WIFI_SCAN_RUNNING || n == WIFI_SCAN_FAILED) {
      delay(100);
      if (n == WIFI_SCAN_RUNNING) {
        n = WiFi.scanComplete();
      } else if (n == WIFI_SCAN_FAILED) {
        if (scanRetries >= maxScanRetries) {
          Log_info("Scan failed after %d retries, giving up", maxScanRetries);
          break;
        }
        scanRetries++;

        // There is a race coniditon that can occur, particularly if you use the async flag of WiFi.scanNetworks(true),
        // where you can race before the data is parsed. scanComplete will be -2, we'll see that and fail out, but then
        // a few microseconds later it actually fills in. This fixes that, in case we ever move back to the async
        // version of scanNetworks, but as long as it's sync above it'll work first shot always.
        Log_verbose("Supposedly failed to finish scan, let's wait 10 seconds before checking again (retry %d/%d)",
                    scanRetries, maxScanRetries);
        delay(10000);
        n = WiFi.scanComplete();
        if (n > 0) {
          Log_verbose("Scan actually did complete, we have %d networks, breaking loop.", n);
          // it didn't actually fail, we just raced before the scan was done filling in data
          break;
        }
        WiFi.scanDelete(); // Clean up failed scan state
        delay(100);
        WiFi.scanNetworks(false);
        delay(500);
        n = WiFi.scanComplete();
      }
    }
  }

  n = WiFi.scanComplete();
  Log_verbose("Scanning networks, final scan result: %d", n);

  // Process each found network
  for (int i = 0; i < n; ++i) {
    if (!WiFi.SSID(i).equals("TRMNL")) {
      String ssid = WiFi.SSID(i);
      int32_t rssi = WiFi.RSSI(i);

      wifi_auth_mode_t encType = WiFi.encryptionType(i);
      bool bIs5GHz = (WiFi.channel(i) >= 36);
      bool open = WiFi.encryptionType(i) == WIFI_AUTH_OPEN;
      bool enterprise = isEnterpriseWifiAuthMode(encType);

      bool found = false;
      for (auto &network : uniqueWifiNetworks) {
        if (network.ssid == ssid && network.is5GHz == bIs5GHz) {
          Serial.println("Equal SSID & WiFi Band");
          found = true;
          if (network.rssi < rssi) {
            network.rssi = rssi;
          }
          break;
        }
      }
      if (!found) {
        uniqueWifiNetworks.push_back({ssid, rssi, open, false, bIs5GHz, enterprise});
      }
    }
  }

  Log_info("Unique networks found: %d", uniqueWifiNetworks.size());
  for (auto &network : uniqueWifiNetworks) {
    Log_info("SSID: %s, RSSI: %d, Open: %d, Band: %s", network.ssid.c_str(), network.rssi, network.open,
             (network.is5GHz) ? "5GHz" : "2.4GHz");
  }

  return uniqueWifiNetworks;
}

std::vector<WifiCredentials> WifiCaptive::matchNetworks(std::vector<WifiNetwork> &scanResults,
                                                        WifiCredentials savedWifis[]) {
  // sort scan results by RSSI
  std::sort(scanResults.begin(), scanResults.end(),
            [](const WifiNetwork &a, const WifiNetwork &b) { return a.rssi > b.rssi; });

  std::vector<WifiCredentials> sortedWifis;
  for (auto &network : scanResults) {
    for (int i = 0; i < WIFI_MAX_SAVED_CREDS; i++) {
      if (network.ssid == savedWifis[i].ssid && network.is5GHz == savedWifis[i].is5GHz) {
        sortedWifis.push_back(savedWifis[i]);
      }
    }
  }

  return sortedWifis;
}

std::vector<WifiNetwork> WifiCaptive::combineNetworks(std::vector<WifiNetwork> &scanResults,
                                                      WifiCredentials savedWifis[]) {
  std::vector<WifiNetwork> combinedWifiNetworks;
  for (auto &network : scanResults) {
    bool found = false;
    for (int i = 0; i < WIFI_MAX_SAVED_CREDS; i++) {
      if (network.ssid == savedWifis[i].ssid) {
        combinedWifiNetworks.push_back(
          {network.ssid, network.rssi, network.open, true, network.is5GHz, network.enterprise});
        found = true;
        break;
      }
    }
    if (!found) {
      combinedWifiNetworks.push_back(
        {network.ssid, network.rssi, network.open, false, network.is5GHz, network.enterprise});
    }
  }
  // add saved wifis that are not combinedWifiNetworks
  for (int i = 0; i < WIFI_MAX_SAVED_CREDS; i++) {
    bool found = false;
    for (auto &network : combinedWifiNetworks) {
      if (network.ssid == savedWifis[i].ssid && network.is5GHz == savedWifis[i].is5GHz) {
        found = true;
        break;
      }
    }
    if (!found && savedWifis[i].ssid != "") {
      combinedWifiNetworks.push_back(
        {savedWifis[i].ssid, -200, false, true, savedWifis[i].is5GHz, savedWifis[i].isEnterprise});
    }
  }

  return combinedWifiNetworks;
}

bool WifiCaptive::autoConnect() {
  Log_info("Trying to autoconnect to wifi...");
  readWifiCredentials();

  int last_used_index = readLastUsedWifiIndex();

  if (_savedWifis[last_used_index].ssid != "") {
    Log_info("Trying to connect to last used %s...", _savedWifis[last_used_index].ssid.c_str());
    WiFi.setSleep(0);
    WiFi.setMinSecurity(WIFI_AUTH_OPEN);
    WiFi.mode(WIFI_STA);

    if (tryConnectWithRetries(_savedWifis[last_used_index], last_used_index)) {
      return true;
    }
  }

  Log_info("Last used network unavailable, scanning for known networks...");
  std::vector<WifiNetwork> scanResults = getScannedUniqueNetworks(true);
  std::vector<WifiCredentials> sortedNetworks = matchNetworks(scanResults, _savedWifis);
  if (sortedNetworks.size() == 0) {
    Log_info("No matched networks found in scan, trying all saved networks...");
    sortedNetworks = std::vector<WifiCredentials>(_savedWifis, _savedWifis + WIFI_MAX_SAVED_CREDS);
  }

  WiFi.mode(WIFI_STA);
  for (auto &network : sortedNetworks) {
    int found_index = findSavedWifiIndex(network);
    if (network.ssid == "" || found_index == last_used_index) {
      continue;
    }

    Log_info("Trying to connect to saved network %s...", network.ssid.c_str());
    if (tryConnectWithRetries(network, found_index)) {
      return true;
    }
  }

  Log_info("Failed to connect to any network");
  return false;
}

bool WifiCaptive::tryConnectWithRetries(const WifiCredentials creds, int last_used_index) {
  for (int attempt = 0; attempt < WIFI_CONNECTION_ATTEMPTS; attempt++) {
    Log_info("Attempt %d to connect to %s (Enterprise: %s, Static IP: %s, IP: %s)", attempt + 1, creds.ssid.c_str(),
             creds.isEnterprise ? "yes" : "no", creds.useStaticIP ? "yes" : "no", creds.staticIP.c_str());
    connect(creds);
    if (WiFi.status() == WL_CONNECTED) {
      Log_info("Connected to %s", creds.ssid.c_str());
      if (last_used_index >= 0) {
        saveLastUsedWifiIndex(last_used_index);
      }
      return true;
    }
    WiFi.disconnect();

    // If this was an enterprise connection, clean up WPA2 Enterprise state
    if (creds.isEnterprise) {
      Log_info("Cleaning up WPA2 Enterprise state after failed attempt");
      disableWpa2Enterprise();
    }

    if (attempt < WIFI_CONNECTION_ATTEMPTS - 1) {
      uint32_t backoff_delay = 2000 * (1 << attempt);
      Log_info("Connection failed, waiting %d ms before retry...", backoff_delay);
      delay(backoff_delay);
    }
  }
  return false;
}

bool checkForSavedCredentials() {
  Preferences preferences;
  preferences.begin("wificaptive", true);
  PreferenceType type = preferences.getType(WIFI_SSID_KEY(0));
  preferences.end();
  return type == PT_STR;
}

void WifiCaptive::setNetworks(const std::vector<ExternalNetwork> &nets) { _networks = nets; }

WifiCredentials WifiCaptive::getLastCredentials() {
  readWifiCredentials();
  return _savedWifis[_lastIndex];
}

void WifiCaptive::setModemConnectCallback(ModemConnectCallback cb) { _modemConnectCallback = cb; }

#ifdef BOARD_TRMNL_X
void WifiCaptive::setModemMac(const String &mac) { _modemMac = mac; }

void WifiCaptive::setModemScanCallback(ModemScanCallback cb) { _modemScanCallback = cb; }
#endif

bool findNetwork(const char *ssid, int32_t *rssi_out) {
  Log_info("Scanning for network: %s", ssid);

  WiFi.mode(WIFI_STA);
  int n = WiFi.scanNetworks(false);

  if (n == 0) {
    Log_info("No networks found");
    return false;
  }

  Log_info("Found %d networks, searching for %s", n, ssid);

  for (int i = 0; i < n; ++i) {
    String scannedSSID = WiFi.SSID(i);

    if (scannedSSID == ssid) {
      int32_t rssi = WiFi.RSSI(i);
      Log_info("Found %s! RSSI: %d dBm", ssid, rssi);

      if (rssi_out) {
        *rssi_out = rssi;
      }

      WiFi.scanDelete();
      return true;
    }
  }

  Log_info("Network '%s' not found", ssid);
  WiFi.scanDelete();
  return false;
}

WifiCaptive WifiCaptivePortal;
