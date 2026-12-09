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

bool checkPanelPower(void) {
  display_set_power_good_timeout_ms(POWER_GOOD_TIMEOUT_MS);
  display_show_msg(const_cast<uint8_t *>(logo_small), PANEL_POWER_CHECKING);

  uint32_t slowest_ms = 0;
  int timed_out = 0;
  int tries_run = 0;
  while (tries_run < MAX_TRIES && !timed_out) {
    tries_run++;
    bbep.einkPower(0);
    delay(2000); // let the rails discharge so each try is a cold start
    uint32_t start_ms = millis();
    if (bbep.einkPower(1) != BBEP_SUCCESS) timed_out++;
    slowest_ms = max(slowest_ms, millis() - start_ms);
  }
  bbep.einkPower(0);

  char line[96];
  snprintf(line, sizeof(line), "%s  slowest %" PRIu32 " ms, %d of %d tries timed out", timed_out ? "FAIL" : "PASS",
           slowest_ms, timed_out, tries_run);
  Log_info_submit("Panel power check %s", line);
  display_show_msg(const_cast<uint8_t *>(logo_small), PANEL_POWER_RESULT, line);
  display_set_power_good_timeout_ms(0); // the firmware default
  return timed_out == 0;
}
#endif // BOARD_TRMNL_X
