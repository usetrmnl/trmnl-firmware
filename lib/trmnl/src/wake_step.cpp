#include <wake_step.h>

// recordExists() first: a read of a missing key logs an error on the device
static WakeStep storedStep(Persistence &persistence) {
  if (!persistence.recordExists(WAKE_STEP_KEY)) return WakeStep::None;
  return (WakeStep)persistence.readUChar(WAKE_STEP_KEY, (uint8_t)WakeStep::None);
}

void wakeStepRecord(Persistence &persistence, WakeStep step) {
  if (storedStep(persistence) == step) return;
  if (step == WakeStep::None) {
    persistence.remove(WAKE_STEP_KEY);
  } else {
    persistence.writeUChar(WAKE_STEP_KEY, (uint8_t)step);
  }
}

WakeStep wakeStepTakeUnfinished(Persistence &persistence) {
  const WakeStep step = storedStep(persistence);
  wakeStepRecord(persistence, WakeStep::None);
  return step;
}

const char *wakeStepName(WakeStep step) {
  switch (step) {
  case WakeStep::None:
    return "none";
  case WakeStep::PanelDraw:
    return "panel draw";
  }
  return "unknown";
}
