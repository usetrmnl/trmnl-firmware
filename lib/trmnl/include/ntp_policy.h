#pragma once

#include <Arduino.h>
#include <string_utils.h>

namespace NtpPolicy {
  // The RTC counter survives deep sleep even when no server has set the wall clock.
  constexpr uint64_t RETRY_US = 30ULL * 60 * 1000000;
  constexpr uint32_t LOCAL_WAIT_MS = 1500;

  inline bool coolingDown(uint64_t now, uint64_t failedAt) {
    return failedAt != 0 && now >= failedAt && now - failedAt < RETRY_US;
  }

  inline String modemCommand(const String &server, bool localHttp) {
    if (server.length() == 0 || server.length() > 253) return "";
    for (size_t i = 0; i < server.length(); i++) {
      if (server[i] < 0x20 || server[i] == 0x7f) return "";
    }
    String cmd = "AT+CIPSNTPCFG=1,0,\"" + escape_modem_param(server) + "\"";
    if (!localHttp) cmd += ",\"time.cloudflare.com\"";
    return cmd;
  }
} // namespace NtpPolicy
