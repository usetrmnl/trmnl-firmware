#pragma once

#include <WiFiClient.h>
#include <WiFiClientSecure.h>

// True when DNS answers 0.0.0.0 for `host`. Arduino core 3's hostByName reports
// that sinkhole answer as success; core 2 already returns false. Logs the same
// line as ResumableWiFiClientSecure so a DNS filter is obvious in the serial log.
bool dnsFilterBlocksHost(const char *host);

// Plain WiFiClient / WiFiClientSecure used by withHttp() for every request that
// is not the resumable trmnl.app client. connect() fails at once on a 0.0.0.0
// answer instead of waiting out the TCP timeout.
class DnsGuardedWiFiClient : public WiFiClient {
public:
  int connect(const char *host, uint16_t port) override;
  int connect(const char *host, uint16_t port, int32_t timeout) override;
};

class DnsGuardedWiFiClientSecure : public WiFiClientSecure {
public:
  int connect(const char *host, uint16_t port) override;
  int connect(const char *host, uint16_t port, int32_t timeout) override;
};
