#include <Arduino.h>
#include <display.h>
#include <epd_driver.h>
#include <panel_power_check.h>

#ifdef BOARD_TRMNL_X

static const int MAX_TRIES = 30;
// Matches the wait a normal draw allows (power_good_timeout)
static const int POWER_GOOD_TIMEOUT_MS = 60000;
static const uint32_t ALL_TRIES_LIMIT_MS = 180000;
static const uint32_t COMMAND_WINDOW_MS = 5000;

static void checkPanelPower(void) {
  display_set_power_good_timeout_ms(POWER_GOOD_TIMEOUT_MS);
  Serial.println("[PANEL] Panel power check started");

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

  Serial.printf("[PANEL] Panel power check %s  slowest %" PRIu32 " ms, %d of %d tries timed out, %" PRIu32
                " s in all\n",
                passed ? "PASS" : "FAIL", slowest_ms, timed_out, tries_run, check_duration_ms / 1000);
  display_set_power_good_timeout_ms(0); // the firmware default
}

void runPanelPowerCheckIfRequested(void) {
  // Only a flasher is a USB host; a charger or dock is not, so a docked board never waits here
  if (!Serial.isPlugged()) return;
  // The prompt repeats each second, so a flasher that opens the port late still sees it
  Serial.setTimeout(1000);
  for (uint32_t start_ms = millis(); millis() - start_ms < COMMAND_WINDOW_MS;) {
    Serial.printf("[PANEL] Send \"%s\" to run the panel power check\n", PANEL_CHECK_COMMAND);
    String command = Serial.readStringUntil('\n');
    command.trim();
    if (command == PANEL_CHECK_COMMAND) return checkPanelPower();
  }
}
#endif // BOARD_TRMNL_X
