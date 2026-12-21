#include <ota_schedule.h>

bool otaForceDue(uint32_t requestedAt, uint32_t lastRequestTried) {
  return requestedAt != 0 && requestedAt != lastRequestTried;
}

bool otaAttemptDue(uint32_t now, uint32_t lastOta, bool forceTried) {
  if (lastOta == 0) return now != 0 || !forceTried;
  if (now == 0) return false;
  return (now - lastOta) >= OTA_RETRY_INTERVAL_SECONDS;
}

uint32_t otaLastAttempt(Persistence &persistence) { return persistence.readUint(OTA_LAST_ATTEMPT_KEY, 0); }

void otaRecordAttempt(Persistence &persistence, uint32_t now) {
  if (now != 0) persistence.writeUint(OTA_LAST_ATTEMPT_KEY, now);
}

uint32_t otaLastForceRequest(Persistence &persistence) { return persistence.readUint(OTA_LAST_FORCE_REQUEST_KEY, 0); }

void otaRecordForceRequest(Persistence &persistence, uint32_t requestedAt) {
  if (otaForceDue(requestedAt, otaLastForceRequest(persistence)))
    persistence.writeUint(OTA_LAST_FORCE_REQUEST_KEY, requestedAt);
}
