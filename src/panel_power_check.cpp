#include <Arduino.h>
#include <display.h>
#include <epd_driver.h>
#include <message_screens.h>
#include <panel_power_check.h>
#include <trmnl_log.h>

#ifdef BOARD_TRMNL_X
#include "logo_small.h"

static const int MAX_TRIES = 30;
// Matches the wait a normal draw allows (power_good_timeout)
static const int POWER_GOOD_TIMEOUT_MS = 60000;
static const uint32_t ALL_TRIES_LIMIT_MS = 180000;

bool checkPanelPower(void) {
  display_set_power_good_timeout_ms(POWER_GOOD_TIMEOUT_MS);
  display_show_msg(const_cast<uint8_t *>(logo_small), PANEL_POWER_CHECKING);

  uint32_t slowest_ms = 0;
  int timed_out = 0;
  int tries_run = 0;
  uint32_t check_start_ms = millis();
  while (tries_run < MAX_TRIES && !timed_out && millis() - check_start_ms < ALL_TRIES_LIMIT_MS) {
    tries_run++;
    bbep.einkPower(0);
    delay(2000); // let the rails discharge so each try is a cold start
    uint32_t start_ms = millis();
    if (bbep.einkPower(1) != BBEP_SUCCESS) timed_out++;
    slowest_ms = max(slowest_ms, millis() - start_ms);
  }
  bbep.einkPower(0);
  uint32_t check_duration_ms = millis() - check_start_ms;
  bool passed = !timed_out && check_duration_ms < ALL_TRIES_LIMIT_MS;

  char line[96];
  snprintf(line, sizeof(line), "%s  slowest %" PRIu32 " ms, %d of %d tries timed out, %" PRIu32 " s in all",
           passed ? "PASS" : "FAIL", slowest_ms, timed_out, tries_run, check_duration_ms / 1000);
  Log_info_submit("Panel power check %s", line);
  display_show_msg(const_cast<uint8_t *>(logo_small), PANEL_POWER_RESULT, line);
  display_set_power_good_timeout_ms(0); // the firmware default
  return passed;
}
#endif // BOARD_TRMNL_X
