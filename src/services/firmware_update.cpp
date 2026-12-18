#include <HTTPClient.h>
#include <config.h>
#ifdef TRMNL_OTA_RELEASE
#include <mbedtls/sha256.h>
#endif
#include <Update.h>
#include <WiFi.h>
#include <http_client.h>
#include <ota_schedule.h>
#include <services/firmware_update.h>
#include <trmnl_log.h>
#include <wifi_network.h>

#include "esp_ota_ops.h"

#ifdef BOARD_TRMNL_X
#include <WifiCaptive.h>
#include <globals.h>
#include <modem.h>
#endif

static const uint32_t FIRST_BYTE_TIMEOUT_MS = 15000;

// Arduino 2's Update.writeStream() fails if the first byte isn't there yet (HTTP) or within 1 s (TLS).
// Arduino 3's waits, but keeps trying long after the connection has closed.
static bool waitForFirstByte(HTTPClient &https) {
  auto &stream = https.getStream();
  uint32_t start_ms = millis();
  while (stream.available() <= 0) {
    uint32_t waited_ms = millis() - start_ms;
    bool connected = https.connected();
    if (!connected || waited_ms >= FIRST_BYTE_TIMEOUT_MS) {
      Log_fatal("%s [%d]: No firmware data after %u ms, %s\r\n", __FILE__, __LINE__, (unsigned)waited_ms,
                connected ? "timed out" : "connection closed");
      return false;
    }
    delay(10);
  }
  return true;
}

FirmwareUpdateService::FirmwareUpdateService(Persistence &persistence, Clock &clock,
                                             int32_t wifiConnectionRssiThreshold)
    : _persistence(persistence), _clock(clock), _wifiConnectionRssiThreshold(wifiConnectionRssiThreshold),
      _firmwareUrl{0} {}

bool FirmwareUpdateService::isUpdateDue(bool update_firmware, const String &firmware_url) {
  Log_info("%s [%d]: update_firmware: %d\r\n", __FILE__, __LINE__, update_firmware);
  if (!update_firmware) return false;

  Log_info("%s [%d]: update firmware. Check URL\r\n", __FILE__, __LINE__);
  if (firmware_url.length() == 0) {
    Log_error("%s [%d]: Empty URL\r\n", __FILE__, __LINE__);
    return false;
  }

  firmware_url.toCharArray(_firmwareUrl, sizeof(_firmwareUrl));
  Log_info("%s [%d]: firmware_url: %s\r\n", __FILE__, __LINE__, _firmwareUrl);

  uint32_t now = _clock.getTime();
  if (!otaAttemptDue(now, otaLastAttempt(_persistence))) {
    Log_info("%s [%d]: Last OTA attempt was < 24h ago, skipping...\r\n", __FILE__, __LINE__);
    return false;
  }

  Log_info("%s [%d]: Last OTA attempt was > 24h ago, proceeding with download...\r\n", __FILE__, __LINE__);
  return true;
}

#ifdef TRMNL_OTA_RELEASE
// Both transports write only the inactive application slot. The offer's signed
// digest covers the entire HTTP body, including the ESP image trailer.
static bool installSignedImage(const String &url) {
  auto partition = esp_ota_get_next_update_partition(nullptr);
  esp_ota_handle_t handle = 0;
  if (!partition || esp_ota_begin(partition, OTA_WITH_SEQUENTIAL_WRITES, &handle) != ESP_OK) return false;
  mbedtls_sha256_context hash;
  mbedtls_sha256_init(&hash);
  bool ok = mbedtls_sha256_starts(&hash, 0) == 0;
  size_t written = 0;
  auto append = [&](const uint8_t *data, size_t size) {
    ok = ok && size <= partition->size - written && esp_ota_write(handle, data, size) == ESP_OK &&
         mbedtls_sha256_update(&hash, data, size) == 0;
    if (ok) written += size;
    return ok;
  };
  bool complete = false;
  if (g_modem && WifiCaptivePortal.getLastCredentials().is5GHz) {
    auto result = g_modem->httpGet(url, append, 0, "", 120000UL);
    complete = result.ok && result.statusCode == 200 && result.bytesReceived == written;
  } else if (ensureWifiConnected()) {
    withHttp(url, [&](HTTPClient *http, HttpError error) -> bool {
      if (!http || error != HttpError::HTTPCLIENT_SUCCESS) return false;
      http->setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);
      if (http->GET() != HTTP_CODE_OK) return false;
      int length = http->getSize();
      if (length <= 0 || static_cast<size_t>(length) > partition->size) return false;
      uint8_t buffer[1024];
      auto &stream = http->getStream();
      stream.setTimeout(15000);
      const uint32_t start = millis();
      while (written < static_cast<size_t>(length) && millis() - start < 120000UL) {
        size_t left = length - written;
        size_t n = stream.readBytes(buffer, left < sizeof(buffer) ? left : sizeof(buffer));
        if (!n || !append(buffer, n)) return false;
      }
      complete = written == static_cast<size_t>(length);
      return complete;
    });
  }
  uint8_t digest[32];
  ok = ok && complete && written && mbedtls_sha256_finish(&hash, digest) == 0;
  mbedtls_sha256_free(&hash);
  for (unsigned i = 0; ok && i < sizeof(digest); ++i) {
    const char *hex = "0123456789abcdef";
    const unsigned offset = url.length() - 68 + 2 * i;
    ok = hex[digest[i] >> 4] == url[offset] && hex[digest[i] & 15] == url[offset + 1];
  }
  if (!ok) {
    esp_ota_abort(handle);
    return false;
  }
  return esp_ota_end(handle) == ESP_OK && esp_ota_set_boot_partition(partition) == ESP_OK;
}
#endif

bool FirmwareUpdateService::performFirmwareUpdate() {
#ifdef TRMNL_OTA_RELEASE
  if (installSignedImage(_firmwareUrl)) return true;
  _failureMessage = FW_UPDATE_FAILED;
  return false;
#else
#ifdef BOARD_TRMNL_X
  if (g_modem && WifiCaptivePortal.getLastCredentials().is5GHz) {
    Log_info("%s [%d]: Starting modem OTA download...\r\n", __FILE__, __LINE__);

    const esp_partition_t *update_partition = esp_ota_get_next_update_partition(nullptr);
    if (!update_partition) {
      Log_fatal("%s [%d]: No OTA partition available\r\n", __FILE__, __LINE__);
      _failureMessage = FW_UPDATE_FAILED;
      return false;
    }

    esp_ota_handle_t ota_handle = 0;
    esp_err_t err = esp_ota_begin(update_partition, OTA_SIZE_UNKNOWN, &ota_handle);
    if (err != ESP_OK) {
      Log_fatal("%s [%d]: esp_ota_begin failed: %s\r\n", __FILE__, __LINE__, esp_err_to_name(err));
      _failureMessage = FW_UPDATE_FAILED;
      return false;
    }

    bool write_ok = true;
    auto result = g_modem->httpGet(
      String(_firmwareUrl),
      [&](const uint8_t *data, size_t len) -> bool {
        esp_err_t e = esp_ota_write(ota_handle, data, len);
        if (e != ESP_OK) {
          Log_fatal("%s [%d]: esp_ota_write failed: %s\r\n", __FILE__, __LINE__, esp_err_to_name(e));
          write_ok = false;
          return false;
        }
        return true;
      },
      0, "", 120000UL);

    if (!result.ok || !write_ok) {
      esp_ota_abort(ota_handle);
      Log_fatal("%s [%d]: Modem OTA download failed\r\n", __FILE__, __LINE__);
      _failureMessage = FW_UPDATE_FAILED;
      return false;
    }

    err = esp_ota_end(ota_handle);
    if (err != ESP_OK) {
      Log_fatal("%s [%d]: esp_ota_end failed: %s\r\n", __FILE__, __LINE__, esp_err_to_name(err));
      _failureMessage = FW_UPDATE_FAILED;
      return false;
    }

    err = esp_ota_set_boot_partition(update_partition);
    if (err != ESP_OK) {
      Log_fatal("%s [%d]: esp_ota_set_boot_partition failed: %s\r\n", __FILE__, __LINE__, esp_err_to_name(err));
      _failureMessage = FW_UPDATE_FAILED;
      return false;
    }

    Log_info("%s [%d]: Modem OTA successful. Rebooting...\r\n", __FILE__, __LINE__);
    return true;
  }
#endif

  if (!ensureWifiConnected()) {
    Log_fatal("%s [%d]: Unable to reconnect WiFi for firmware update\r\n", __FILE__, __LINE__);
    _failureMessage = API_FIRMWARE_UPDATE_ERROR;
    return false;
  }

  bool ota_ok = false;
  withHttp(_firmwareUrl, [&](HTTPClient *https, HttpError errorCode) -> bool {
    if (errorCode != HttpError::HTTPCLIENT_SUCCESS || !https) {
      Log_fatal("%s [%d]: Unable to connect for firmware update\r\n", __FILE__, __LINE__);
      _failureMessage = WiFi.RSSI() > _wifiConnectionRssiThreshold ? API_FIRMWARE_UPDATE_ERROR : WIFI_WEAK;
      return false;
    }

    int httpCode = https->GET();
    if (httpCode == HTTP_CODE_OK) {
      Log_info("%s [%d]: Downloading .bin file...\r\n", __FILE__, __LINE__);

      size_t contentLength = https->getSize();
      if (Update.begin(contentLength)) {
        Log_info("%s [%d]: Firmware update start\r\n", __FILE__, __LINE__);

        if (!waitForFirstByte(*https)) {
          Update.abort();
          _failureMessage = API_FIRMWARE_UPDATE_ERROR;
        } else if (Update.writeStream(https->getStream())) {
          if (Update.end(true)) {
            Log_info("%s [%d]: Firmware update successful. Rebooting...\r\n", __FILE__, __LINE__);
            ota_ok = true;
          } else {
            Log_fatal("%s [%d]: Firmware update failed! %s\r\n", __FILE__, __LINE__, Update.errorString());
            _failureMessage = FW_UPDATE_FAILED;
          }
        } else {
          Log_fatal("%s [%d]: Write to firmware update stream failed! %s\r\n", __FILE__, __LINE__,
                    Update.errorString());
          _failureMessage = FW_UPDATE_FAILED;
        }
      } else {
        Log_fatal("%s [%d]: Begin firmware update failed!\r\n", __FILE__, __LINE__);
        _failureMessage = FW_UPDATE_FAILED;
      }
    } else {
      Log_fatal("%s [%d]: Firmware GET failed, code: %d\r\n", __FILE__, __LINE__, httpCode);
      _failureMessage = API_FIRMWARE_UPDATE_ERROR;
    }
    return false;
  });
  return ota_ok;
#endif
}

FirmwareUpdateResult FirmwareUpdateService::performUpdate() {
  _failureMessage = NONE;
  FirmwareUpdateResult result;

  uint32_t now = _clock.getTime();
  if (!performFirmwareUpdate()) {
    Log_info("%s [%d]: OTA update failed, storing the timestamp to prevent boot looping.\r\n", __FILE__, __LINE__);
    otaRecordAttempt(_persistence, now);
    result.failureMessage = _failureMessage;
    return result;
  }

  result.updated = true;
  return result;
}
