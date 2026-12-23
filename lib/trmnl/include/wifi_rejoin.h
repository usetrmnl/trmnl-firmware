#pragma once

#include <stdint.h>
#include <string.h>

// A short-lived hint for stationary displays. No password, DHCP lease or Arduino heap data in RTC.
struct WifiRejoinHint {
  static constexpr uint8_t maxUses = 24;
  char ssid[33];
  uint8_t bssid[6];
  uint8_t channel;
  uint8_t uses;

  static bool goodSignal(int rssi) { return rssi >= -75 && rssi < 0; }

  static bool validAddress(const uint8_t *address) {
    static constexpr uint8_t zero[6] = {};
    return address && !(address[0] & 1) && memcmp(address, zero, sizeof(zero)) != 0;
  }

  bool matches(const char *name) const {
    return channel > 0 && channel <= 14 && uses < maxUses && validAddress(bssid) && name && name[0] &&
           strncmp(ssid, name, sizeof(ssid)) == 0;
  }

  // The driver starts at the hinted channel but may find the same AP on another channel.
  // Learn its actual channel without extending the periodic strongest-AP scan deadline.
  bool confirm(const uint8_t *address, int ch, int rssi) {
    if (!channel || uses >= maxUses || !validAddress(address) || memcmp(bssid, address, sizeof(bssid)) != 0 || ch < 1 ||
        ch > 14 || !goodSignal(rssi)) {
      channel = 0;
      return false;
    }
    channel = static_cast<uint8_t>(ch);
    ++uses;
    return true;
  }

  void remember(const char *name, const uint8_t *address, int ch, int rssi) {
    channel = 0;
    if (!name || !name[0] || strlen(name) >= sizeof(ssid) || !validAddress(address) || ch < 1 || ch > 14 ||
        !goodSignal(rssi))
      return;
    memcpy(ssid, name, strlen(name) + 1);
    memcpy(bssid, address, sizeof(bssid));
    channel = static_cast<uint8_t>(ch);
    uses = 0;
  }
};
