#pragma once

#include <persistence_interface.h>
#include <stdint.h>

#define WAKE_STEP_KEY "wake_step"

// The step a wake is in, kept in NVS until it reaches deep sleep: a device that runs flat loses its
// RTC memory, so only flash can tell the next boot where a wake that never slept stopped.
enum class WakeStep : uint8_t {
  None = 0,
  PanelDraw = 1,
};

// Writes only when the step changes: every write is an NVS entry.
void wakeStepRecord(Persistence &persistence, WakeStep step);

// The step the last wake left behind (None when it reached deep sleep), and clears it.
WakeStep wakeStepTakeUnfinished(Persistence &persistence);

const char *wakeStepName(WakeStep step);
