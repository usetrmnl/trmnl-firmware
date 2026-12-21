#pragma once

#include <Arduino.h>
#include <display.h>
#include <misc/clock.h>
#include <persistence_interface.h>

struct FirmwareUpdateResult {
  bool updated = false;
  MSG failureMessage = NONE;
};

class FirmwareUpdateService {
public:
  FirmwareUpdateService(Persistence &persistence, Clock &clock, int32_t wifiConnectionRssiThreshold);

  bool isUpdateDue(bool update_firmware, const String &firmware_url, uint32_t force_update_requested_at);
  FirmwareUpdateResult performUpdate();

private:
  bool performFirmwareUpdate();

  Persistence &_persistence;
  Clock &_clock;
  int32_t _wifiConnectionRssiThreshold;
  MSG _failureMessage = NONE;
  char _firmwareUrl[1024];
  uint32_t _forceUpdateRequestedAt = 0;
};
