#include "dns_guarded_clients.h"

#include <WiFi.h>
#include <esp32-hal-log.h>
#include <trmnl_log.h>

#undef connect

bool dnsFilterBlocksHost(const char *host) {
  if (!host || !host[0]) return false;

  IPAddress address;
  if (!WiFi.hostByName(host, address)) return false;
  // DNS filters answer 0.0.0.0 to block a name; core 3.x hostByName reports that as success.
  if (address == IPAddress(0, 0, 0, 0)) {
    // log_e matches ResumableWiFiClientSecure. Log_error_serial is what the setup
    // console shows once verbose logging is on (log_e can be dropped there).
    log_e("DNS answered 0.0.0.0 for %s: a DNS filter on this network may block it", host);
    Log_error_serial("DNS answered 0.0.0.0 for %s: a DNS filter on this network may block it", host);
    return true;
  }
  return false;
}

int DnsGuardedWiFiClient::connect(const char *host, uint16_t port) {
  if (dnsFilterBlocksHost(host)) return 0;
  return WiFiClient::connect(host, port);
}

int DnsGuardedWiFiClient::connect(const char *host, uint16_t port, int32_t timeout) {
  if (dnsFilterBlocksHost(host)) return 0;
  return WiFiClient::connect(host, port, timeout);
}

int DnsGuardedWiFiClientSecure::connect(const char *host, uint16_t port) {
  if (dnsFilterBlocksHost(host)) return 0;
  return WiFiClientSecure::connect(host, port);
}

int DnsGuardedWiFiClientSecure::connect(const char *host, uint16_t port, int32_t timeout) {
  if (dnsFilterBlocksHost(host)) return 0;
  return WiFiClientSecure::connect(host, port, timeout);
}
