#ifndef WiFiCaptive_h
#define WiFiCaptive_h

#include <ArduinoJson.h>
#include <AsyncJson.h>
#include <AsyncTCP.h> //https://github.com/me-no-dev/AsyncTCP using the latest dev version from @me-no-dev
#include <DNSServer.h>
#include <ESPAsyncWebServer.h> //https://github.com/me-no-dev/ESPAsyncWebServer using the latest dev version from @me-no-dev
#include <atomic>
#include <esp_wifi.h> //Used for mpdu_rx_disable android workaround
#include <functional>
#include <mutex>
#include <vector>

#include "Preferences.h"
#include "WifiCaptivePage.h"
#include "wifi-types.h"

#define WIFI_SSID                "TRMNL"
#define WIFI_PASSWORD            NULL

// Define the DNS interval in milliseconds between processing DNS requests
#define DNS_INTERVAL             60
// Define the maximum number of clients that can connect to the server
#define MAX_CLIENTS              4
// Define the WiFi channel to be used (channel 6 in this case)
#define WIFI_CHANNEL             6
// Define the maximum number of possible saved credentials
#define WIFI_MAX_SAVED_CREDS     5
// Define the maximum number of connection attempts
#define WIFI_CONNECTION_ATTEMPTS 3
// Define max connection timeout
#define CONNECTION_TIMEOUT       15000

#define WIFI_SSID_KEY(i)         ("wifi_" + String(i) + "_ssid").c_str()
#define WIFI_PSWD_KEY(i)         ("wifi_" + String(i) + "_pswd").c_str()
#define WIFI_5GHZ_KEY(i)         ("wifi_" + String(i) + "_5g").c_str()
#define WIFI_ENT_KEY(i)          ("wifi_" + String(i) + "_ent").c_str()
#define WIFI_USERNAME_KEY(i)     ("wifi_" + String(i) + "_username").c_str()
#define WIFI_IDENTITY_KEY(i)     ("wifi_" + String(i) + "_identity").c_str()
// Static IP keys
#define WIFI_STATIC_IP_KEY(i)    ("wifi_" + String(i) + "_sip").c_str()
#define WIFI_STATIC_GW_KEY(i)    ("wifi_" + String(i) + "_sgw").c_str()
#define WIFI_STATIC_SN_KEY(i)    ("wifi_" + String(i) + "_ssn").c_str()
#define WIFI_STATIC_DNS1_KEY(i)  ("wifi_" + String(i) + "_dns1").c_str()
#define WIFI_STATIC_DNS2_KEY(i)  ("wifi_" + String(i) + "_dns2").c_str()
#define WIFI_USE_STATIC_KEY(i)   ("wifi_" + String(i) + "_usip").c_str()

#define WIFI_LAST_INDEX          "wifi_last_index"
// Set when the user asks for the portal on a device that already has networks saved
#define WIFI_PORTAL_REQUEST_KEY  "portal_req"
// How the join that restarted the device failed (a WifiConnectionState), for the portal that follows
#define WIFI_PORTAL_FAILURE_KEY  "portal_fail"

struct WifiNetworkList;

struct ExternalNetwork {
  String ssid;
  int32_t rssi;
  bool open;
  bool is5GHz;
  bool enterprise;
};

class WifiCaptive {
private:
  DNSServer *_dnsServer;
  AsyncWebServer *_server;
  std::atomic<bool> _exitRequested{false};
  WifiCredentials _enterprise_credentials;
  std::atomic<WifiConnectionState> _connectionState{WifiConnectionState::Idle};
  std::atomic<uint32_t> _connectionRequestedAt{0};
  std::mutex _submissionMutex;
  struct Submission {
    WifiCredentials credentials;
    String server, band;
    bool serverGiven = false;
  };
  Submission _submission;
  bool _pendingSubmission = false;
  bool _acceptSubmissions = false;
  bool _resetRequested = false;
  bool _acceptResets = false;

  std::function<void()> _resetcallback;
  std::function<void()> _tickCallback = nullptr;
  String _hostname = "";

  WifiCredentials _savedWifis[WIFI_MAX_SAVED_CREDS];
  int _lastIndex = 0;

  std::vector<ExternalNetwork> _networks;
  struct ScanNetworks {
    std::vector<WifiNetwork> annotated;
    std::vector<ExternalNetwork> discovered;
  };
  class ScanCache {
  public:
    struct Request {
      bool requested = false;
      uint32_t generation = 0;
    };
    void begin(ScanNetworks value, bool external);
    WifiNetworkList read(bool force);
    std::vector<ExternalNetwork> latest();
    Request takeRequest();
    void publish(Request request, ScanNetworks value);
    void retry();

  private:
    std::mutex mutex;
    ScanNetworks value;
    uint32_t generation = 0;
    bool external = false, ready = false, pending = false, refreshing = false;
  };
  ScanCache _scanCache;
  ScanCache::Request _nativeScanRequest;
  bool _useExternalScan = false;
  bool _nativeScanRunning = false;
  ScanNetworks externalScanSnapshot();
  void serviceNetworkScan();
  bool connectAndSave(WifiCredentials credentials, const String &server, const String &band, bool serverGiven,
                      bool &connectedViaModem);

  using ModemConnectCallback = std::function<bool(const String &ssid, const String &pass)>;
  ModemConnectCallback _modemConnectCallback;
#ifdef BOARD_TRMNL_X
  String _modemMac;
  using ModemScanCallback = std::function<std::vector<ExternalNetwork>()>;
  ModemScanCallback _modemScanCallback;
#endif

  void setUpDNSServer(DNSServer &dnsServer, const IPAddress &localIP);
  void readWifiCredentials();
  void writeWifiCredentials();
  void saveLastUsedWifiIndex(int index);
  int readLastUsedWifiIndex();
  void clearPortalRequest();
  int findSavedWifiIndex(const WifiCredentials credentials);
  bool tryConnectWithRetries(const WifiCredentials creds, int last_used_index);
  std::vector<WifiCredentials> matchNetworks(std::vector<WifiNetwork> &scanResults, WifiCredentials wifiCredentials[]);
  std::vector<WifiNetwork> getScannedUniqueNetworks(bool runScan);
  std::vector<WifiNetwork> combineNetworks(std::vector<WifiNetwork> &scanResults, WifiCredentials wifiCredentials[]);
  WifiConnectionState classifyConnectionFailure(const WifiConnectionResult &result);

public:
  bool enqueueCredentials(const WifiCredentials &, const String &server, const String &band, bool fromBle,
                          bool serverGiven);
  std::vector<ExternalNetwork> pairingNetworks();
  wl_status_t connect(const WifiCredentials credentials);

  /// @brief Starts WiFi configuration portal.
  /// @return True if successfully connected to provided SSID, false otherwise.
  bool startPortal();

  /// @brief Returns the SSID broadcast by the setup access point (e.g. "TRMNL-4D4CF0").
  ///        Derived from the eFuse MAC, so it is stable and available before startPortal().
  String getAPSSID();

  /// @brief Checks if any ssid is saved
  /// @return True if any ssis is saved, false otherwise
  bool isSaved();

  /// @brief Resets all saved credentials
  void resetSettings();

  /// @brief Asks for the portal on the next WiFi session even though networks are saved. The saved
  ///        networks are kept. Persisted, so it survives the restart after a failed join.
  void requestPortal();

  /// @brief True when the portal should open: nothing is saved, or requestPortal() was called.
  bool isPortalNeeded();

  /// @brief Saves a network that was just joined (up to WIFI_MAX_SAVED_CREDS): it goes to the front and
  ///        is tried first from now on. One with the same SSID and band is replaced, else the oldest
  ///        is dropped when full.
  void saveWifiCredentials(const WifiCredentials credentials);

  /// @brief Forgets the saved network in slot `index`, if its SSID is `ssid`.
  bool forgetWifiCredentials(int index, const String &ssid);

  /// @brief Copies the saved networks (empty slots left out); returns the last used one's position.
  int getSavedCredentials(std::vector<WifiCredentials> &out);

  /// @brief Saves the API server ("" for the default). Changing it clears the pairing.
  void saveApiServer(String url);

  /// @brief sets the function callback that is triggered when uses performs soft reset
  /// @param func reset callback
  void setResetSettingsCallback(std::function<void()> func);

  /// @brief Sets the device hostname applied when connecting. Set at boot by the app;
  ///        the portal updates it when the user saves a custom hostname.
  void setHostname(const String &hostname);

  /// @brief Returns the hostname set via setHostname(), or "" if none is set.
  String getHostname();

  /// @brief Connects to the saved SSID with the best signal strength
  /// @return True if successfully connected to saved SSID, false otherwise.
  bool autoConnect();

  /// @brief Replaces the internal WiFi scan list with an externally provided one.
  ///        Call before startPortal() so the portal shows these networks exclusively.
  void setNetworks(const std::vector<ExternalNetwork> &nets);

  /// @brief Returns the last successfully used WiFi credentials (including is5GHz flag).
  WifiCredentials getLastCredentials();

  /// @brief Registers a callback used to connect to 5 GHz networks via the modem.
  void setModemConnectCallback(ModemConnectCallback cb);
#ifdef BOARD_TRMNL_X
  /// @brief Sets the modem (5 GHz) MAC address shown in the captive portal.
  void setModemMac(const String &mac);

  /// @brief Registers a callback used to re-scan networks via the modem on demand (e.g. Refresh button).
  void setModemScanCallback(ModemScanCallback cb);
#endif

  /// @brief Sets a callback invoked every portal loop iteration (approx. every 60 ms).
  ///        Use to poll hardware (e.g., touchbar) while the portal is blocking.
  void setPortalTickCallback(std::function<void()> func);

  /// @brief Checks if there are saved WiFi credentials
  /// @return True if there are saved credentials, false otherwise.
};

bool checkForSavedCredentials();

/// @brief Searches for a specific WiFi network by SSID
/// @param ssid The SSID to search for
/// @param rssi_out Optional pointer to receive signal strength (RSSI in dBm, -100 to 0)
/// @return True if network is found, false otherwise
bool findNetwork(const char *ssid, int32_t *rssi_out = nullptr);

extern WifiCaptive WifiCaptivePortal;

#endif
