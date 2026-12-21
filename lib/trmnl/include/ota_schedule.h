#pragma once

#include <persistence_interface.h>
#include <stdint.h>

constexpr uint32_t OTA_RETRY_INTERVAL_SECONDS = 24UL * 60 * 60;
#define OTA_LAST_ATTEMPT_KEY       "last_ota"
#define OTA_LAST_FORCE_REQUEST_KEY "last_force_ota"

// The server's force_update_requested_at allows one attempt without the 24 h wait each time it changes.
// It is only compared with the last one tried, never with the clock. 0 = no request.
bool otaForceDue(uint32_t requestedAt, uint32_t lastRequestTried);

// forceTried: the server's current force request was tried already. The time of that attempt is
// unknown if the clock wasn't set, so without a clock it is not tried again.
bool otaAttemptDue(uint32_t now, uint32_t lastOta, bool forceTried = false);
uint32_t otaLastAttempt(Persistence &persistence);
void otaRecordAttempt(Persistence &persistence, uint32_t now);
uint32_t otaLastForceRequest(Persistence &persistence);
void otaRecordForceRequest(Persistence &persistence, uint32_t requestedAt);
