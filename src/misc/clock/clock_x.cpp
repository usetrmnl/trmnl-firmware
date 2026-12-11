#include <misc/clock.h>

#ifdef INCLUDE_CLOCK_X

#include <Arduino.h>
#include <ArduinoLog.h>
#include <WifiCaptive.h>
#include <globals.h>

#include "modem.h"

bool ClockX::sync(Preferences &prefs, const String &ntpServer, bool localHttp) {
  if (!(g_modem && WifiCaptivePortal.getLastCredentials().is5GHz)) {
    return Clock::sync(prefs, ntpServer, localHttp);
  }

  const time_t t = g_modem->getSntpTime(ntpServer, localHttp);
  if (t <= 0) return false;
  struct timeval tv = {t, 0};
  struct tm timeinfo = {};
  if (settimeofday(&tv, nullptr) != 0 || !getLocalTime(&timeinfo, 200)) return false;
  prefs.putUInt("last_sync", static_cast<uint32_t>(t));
  Log.info("%s [%d]: Current time - %s\r\n", __FILE__, __LINE__, asctime(&timeinfo));
  return true;
}

#endif // INCLUDE_CLOCK_X
