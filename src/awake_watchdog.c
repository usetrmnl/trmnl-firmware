// C, not C++: IDF 4.4's wdt_hal.h does not compile as C++
#include <awake_watchdog.h>
#include <stdbool.h>

#include "hal/misc.h" // IDF 4.4's ESP32-S3 rwdt_ll.h uses it without including it
#include "hal/rwdt_ll.h"
#include "hal/wdt_hal.h"
#include "soc/rtc.h"

static wdt_hal_context_t awake_watchdog;
static bool awake_watchdog_running = false;

void awake_watchdog_start(uint32_t timeout_ms) {
  const uint32_t ticks = (uint64_t)timeout_ms * rtc_clk_slow_freq_get_hz() / 1000;
  wdt_hal_init(&awake_watchdog, WDT_RWDT, 0, false);
  wdt_hal_write_protect_disable(&awake_watchdog);
  wdt_hal_config_stage(&awake_watchdog, WDT_STAGE0, ticks, WDT_STAGE_ACTION_RESET_RTC);
  rwdt_ll_set_pause_in_sleep_en(awake_watchdog.rwdt_dev, false); // wdt_hal_init pauses it in sleep
  wdt_hal_enable(&awake_watchdog);
  wdt_hal_write_protect_enable(&awake_watchdog);
  awake_watchdog_running = true;
}

void awake_watchdog_stop(void) {
  if (!awake_watchdog_running) return;
  wdt_hal_write_protect_disable(&awake_watchdog);
  wdt_hal_disable(&awake_watchdog);
  wdt_hal_write_protect_enable(&awake_watchdog);
  awake_watchdog_running = false;
}
