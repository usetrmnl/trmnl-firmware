#include <Arduino.h>
#include <Wire.h>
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

// A TPS65185 register, or FF when the chip does not answer
static uint8_t powerChipRegister(uint8_t reg) {
  Wire.beginTransmission(0x68);
  Wire.write(reg);
  if (Wire.endTransmission() != 0 || Wire.requestFrom(0x68, 1) != 1) return 0xFF;
  return Wire.read();
}

void logPanelPowerFaults(void) {
  // FastEPD's power-down after the timeout resets the chip's registers, so power up once more to read them.
  // TCA9535 pins in the order FastEPD's EPDiyV7EinkPower() switches them
  static const uint8_t POWER_UP_PINS[] = {8, 9, 13, 11, 12};   // OE, GMOD, WAKEUP, PWRUP, VCOM_CTRL
  static const uint8_t POWER_DOWN_PINS[] = {11, 12, 8, 9, 13}; // WAKEUP last

  delay(2000); // let the rails discharge so this is a cold start
  for (uint8_t pin : POWER_UP_PINS)
    bbep.ioWrite(pin, HIGH);
  delay(400); // the chip gives its 6 supplies 50 ms each and waits 6 ms between them

  // INT2 names the rail that is out of regulation, PG the rails that are good (FA = all of them)
  uint8_t int1 = powerChipRegister(0x07), int2 = powerChipRegister(0x08), pg = powerChipRegister(0x0F);
  for (uint8_t pin : POWER_DOWN_PINS)
    bbep.ioWrite(pin, LOW);
  Log_error("Panel power chip INT1 %02X INT2 %02X PG %02X", int1, int2, pg);
}
#endif // BOARD_TRMNL_X
