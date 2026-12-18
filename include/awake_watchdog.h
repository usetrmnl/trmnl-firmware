#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Resets the chip from the RTC watchdog after timeout_ms, even with interrupts off or in light sleep,
// where esp_timer and the interrupt and task watchdogs stop.
  void awake_watchdog_start(uint32_t timeout_ms);

// Call before deep sleep, where it would keep counting. Does nothing if it was not started.
  void awake_watchdog_stop(void);

#ifdef __cplusplus
}
#endif
