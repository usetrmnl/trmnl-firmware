#pragma once

#include <refresh_interval.h>

namespace outage {
#ifdef TRMNL_LOCAL_SERVER
  constexpr bool localDisplay = true;
#else
  constexpr bool localDisplay = false;
#endif

  // One-based NVS counter. The extra state remembers that the warning was already shown.
  // The fifth failed scheduled wake follows 5 + 10 + 20 + 20 minutes of retries.
  constexpr uint8_t warningAttempt = 5;
  constexpr uint8_t warned = warningAttempt + 1;
  constexpr uint8_t attempt(int stored) {
    return stored < 1 ? 1 : (stored > warned ? warned : static_cast<uint8_t>(stored));
  }
  constexpr uint8_t advance(uint8_t current) { return current >= warned ? warned : current + 1; }
  constexpr bool showWarning(uint8_t current) { return current == warningAttempt; }
} // namespace outage
