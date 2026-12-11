#pragma once

#include <stdint.h>

uint32_t sleepDurationSeconds(uint32_t now, uint32_t lastSleep);

// The X retains an RTC microsecond counter during deep sleep. It may reset on power loss.
inline uint32_t rtcSleepDurationSeconds(uint64_t now, uint64_t lastSleep) {
  if (!lastSleep || now < lastSleep) return 0;
  const uint64_t seconds = (now - lastSleep) / 1000000ULL;
  return seconds > UINT32_MAX ? 0 : static_cast<uint32_t>(seconds);
}

// Return the interval actually armed, or zero if even the known-safe fallback failed.
template <typename Arm> uint64_t armSleepTimer(uint64_t requested, uint64_t fallback, Arm arm) {
  if (requested && arm(requested)) return requested;
  return fallback && arm(fallback) ? fallback : 0;
}
