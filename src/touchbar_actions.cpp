#include "touchbar_actions.h"

#ifdef BOARD_TRMNL_X

#include <config.h>
#include <display.h>
#include <esp_rtc_time.h>
#include <esp_system.h>
#include <globals.h>
#include <status_screens.h>
#include <touchbar_indicator.h>
#include <trmnl_log.h>

#include "IQS323.h"
#include "cached_images.h"
#include "displayed_image.h"
#include "iqs323_task.h"
#include "menu.h"
#include "rtc_wake_stub_trmnl_x.h"
#include "sleep_session.h"
#include "touchbar_gesture.h"

// Touchbar indicator to redraw after a full-refresh (e.g. logo screen)
static touchbar_side_t pending_indicator_side = TOUCHBAR_LEFT;
static bool has_pending_indicator = false;
static bool staying_awake = false;

// Draws the touch arrow indicator now, then queues up an arrow redraw after the loading logo (if needed)
static void show_touchbar_indicator(touchbar_side_t side) {
  display_draw_touchbar_indicator(side);
  DisplayedImage::cover();
  pending_indicator_side = side;
  has_pending_indicator = true;
}

// The touch bar's control scheme for the menu (menu.h): left is up, right is down, the middle selects

static const menu_hint_t touchbar_menu_hints[MENU_HINT_SLOTS] = {
    {"Up", MENU_HINT_ICON_UP},
    {"Select", MENU_HINT_ICON_NONE},
    {"Down", MENU_HINT_ICON_DOWN},
};

// Touch starts not reported yet (bit n: channel n). The menu reads the bar between display
// updates, so it goes by touch starts: a tap during an update still counts.
static uint8_t touchbar_menu_pending_starts = 0;

static void touchbar_menu_begin(void) {
  iqs323_task_set_streaming_mode(true); // fresh touch data while the menu polls
  iqs323_task_take_touch_starts();      // the middle tap that opened the menu
  touchbar_menu_pending_starts = 0;
}

static void count_menu_touches(void);
static void recalibrate_after_menu_tap_if_released(bool menu_ending);

static void touchbar_menu_end(void) {
  recalibrate_after_menu_tap_if_released(true);
  iqs323_task_set_streaming_mode(false);
}

static menu_input_t touchbar_menu_read(void) {
  recalibrate_after_menu_tap_if_released(false);
  count_menu_touches();
  touchbar_menu_pending_starts |= iqs323_task_take_touch_starts();
  for (uint8_t channel = 0; channel < 3; channel++) {
    if (!(touchbar_menu_pending_starts & (1 << channel))) continue;
    touchbar_menu_pending_starts &= ~(1 << channel);
    switch (channel) {
    case 0:
      return menu_input_t::UP;
    case 2:
      return menu_input_t::DOWN;
    default:
      return menu_input_t::SELECT;
    }
  }
  return menu_input_t::NONE;
}

// Shown on the first touch, since the touch bar used to work differently, and from the main menu
static const menu_tutorial_t touchbar_tutorial = {
    "Touchbar Tutorial",
    "Learn how to use the touchbar",
    "Touch controls have recently been improved. Here's how it works.",
    {
        {"Left Tap", "Previous screen", "Previous"},
        {"Center Tap", "Open the menu", "Menu"},
        {"Right Tap", "Next screen", "Next"},
    },
    "Try it: tap left, then center, then right.",
    "Tap anywhere to continue",
    true,
    PREFERENCES_TOUCHBAR_TUTORIAL_KEY,
};

static bool touchbar_menu_select_down(void) {
  touchbar_snapshot_t snap;
  iqs323_task_read_snapshot(&snap);
  return snap.ch1_touch;
}

static const menu_controls_t touchbar_menu_controls = {
    touchbar_menu_hints, touchbar_menu_begin,       touchbar_menu_end,
    touchbar_menu_read,  touchbar_menu_select_down, &touchbar_tutorial,
};

// The wake stub can read too early to see the middle touched
#define TOUCHBAR_LOCKED_WAKE_WAIT_MS 500

// The factory's check that each zone works before the device ships, from the setup portal
static const menu_tutorial_t touchbar_ship_check = {
    nullptr,
    "Prepare for Shipping",
    "Test the touchbar, then the device shuts down for shipment.",
    {
        {"Left Tap", nullptr, "Left"},
        {"Center Tap", nullptr, "Center"},
        {"Right Tap", nullptr, "Right"},
    },
    "Tap left, then center, then right.",
    "Touchbar OK! Shutting down for shipment.",
    false,
    nullptr,
};

#define TOUCHBAR_SHIP_CHECK_HOLD_MS 2000
#define TOUCHBAR_STAY_AWAKE_MS      20000

static bool touchbar_locked(void) { return preferences.getBool(PREFERENCES_TOUCHBAR_LOCKED_KEY, false); }

// Whether the middle stays held for MENU_UNLOCK_HOLD_MS from boot
static bool touchbar_unlock_held(void) {
  TouchbarHoldTracker hold(1 << 1, MENU_UNLOCK_HOLD_MS, startup_time);
  const unsigned long start = millis();
  bool touched = false;
  while (true) {
    const bool down = touchbar_menu_select_down();
    if (hold.poll(down ? 1 << 1 : 0)) return true;
    if (down) {
      touched = true;
    } else if (touched || millis() - start >= TOUCHBAR_LOCKED_WAKE_WAIT_MS) {
      return false;
    }
    delay(20);
  }
}

// Ignores the touch unless the middle is held to unlock. Returns only if a refresh is due, for the
// wake to fetch it.
static void touchbar_locked_wake(void) {
  iqs323_task_set_streaming_mode(true);
  const bool unlock = touchbar_unlock_held();
  iqs323_task_set_streaming_mode(false);
  if (!unlock) {
    Log_info("Touch bar locked - ignoring the touch");
    goToSleepKeepingTimer();
    return;
  }
  Log_info("Touch bar locked - asking to unlock");
  if (menu_run_unlock_prompt(touchbar_menu_controls)) Log_info("Touch bar unlocked");
  show_last_image_and_sleep();
}

// 20 taps in 4 h likely mean the bar is touching itself, some only every 5-10 minutes.
// A recalibration, as on a reset, stops it for a while. Every touch counts: in the menu too (a bar
// tapping itself every few seconds would otherwise keep it open, each tap restarting its timeout), and
// those thrown away while the X fetches or draws, so a bar that taps fast is caught in seconds.
#define TOUCHBAR_RECALIBRATION_TAPS     20
#define TOUCHBAR_RECALIBRATION_WINDOW_S (4 * 3600)
#define TOUCHBAR_RELEASE_WAIT_MS        2000 // a bar touching itself may never let go

// Where a counted tap came from, for the error the recalibration stores
enum touchbar_tap_source_t : uint8_t { TOUCHBAR_TAP_WAKE, TOUCHBAR_TAP_AWAKE, TOUCHBAR_TAP_MENU, TOUCHBAR_TAP_DROPPED };

// RTC memory, so taps count across deep sleeps: when each of the taps before this one came, oldest at next_tap_slot
RTC_DATA_ATTR static uint32_t earlier_tap_times_s[TOUCHBAR_RECALIBRATION_TAPS - 1];
RTC_DATA_ATTR static uint8_t earlier_tap_sources[TOUCHBAR_RECALIBRATION_TAPS - 1];
RTC_DATA_ATTR static uint8_t next_tap_slot = 0;
RTC_DATA_ATTR static uint8_t recorded_taps = 0; // up to TOUCHBAR_RECALIBRATION_TAPS - 1

// A finger still on the bar would be calibrated in as its baseline
static void wait_for_touchbar_release(void) {
  const uint32_t start_ms = millis();
  touchbar_snapshot_t snap;
  iqs323_task_read_snapshot(&snap);
  while ((snap.ch0_touch || snap.ch1_touch || snap.ch2_touch) && millis() - start_ms < TOUCHBAR_RELEASE_WAIT_MS) {
    delay(20);
    iqs323_task_read_snapshot(&snap);
  }
}

// True on the TOUCHBAR_RECALIBRATION_TAPS-th tap in TOUCHBAR_RECALIBRATION_WINDOW_S, with the error stored
static bool count_tap(touchbar_tap_source_t source) {
  const uint32_t now_s = esp_rtc_get_time_us() / 1000000;
  const uint32_t oldest_s = earlier_tap_times_s[next_tap_slot];
  const uint8_t oldest_source = earlier_tap_sources[next_tap_slot];
  earlier_tap_times_s[next_tap_slot] = now_s;
  earlier_tap_sources[next_tap_slot] = source;
  next_tap_slot = (next_tap_slot + 1) % (TOUCHBAR_RECALIBRATION_TAPS - 1);
  if (recorded_taps < TOUCHBAR_RECALIBRATION_TAPS - 1) {
    recorded_taps++;
    return false;
  }
  // The RTC clock restarts on power-on: an older time from before it underflows and never counts
  if (now_s - oldest_s >= TOUCHBAR_RECALIBRATION_WINDOW_S) return false;

  // The window's taps: the oldest, just replaced, and the slots, which now end with this one
  unsigned taps[4] = {0, 0, 0, 0};
  if (oldest_source < 4) taps[oldest_source]++;
  for (uint8_t slot = 0; slot < TOUCHBAR_RECALIBRATION_TAPS - 1; slot++) {
    if (earlier_tap_sources[slot] < 4) taps[earlier_tap_sources[slot]]++;
  }
  static const char *const source_names[4] = {"wake", "awake", "menu", "dropped"};
  Log_error("Touch bar: %d taps in %u s (%u wake, %u awake, %u menu, %u dropped; last %s) - recalibrating. %s",
            TOUCHBAR_RECALIBRATION_TAPS, (unsigned)(now_s - oldest_s), taps[TOUCHBAR_TAP_WAKE],
            taps[TOUCHBAR_TAP_AWAKE], taps[TOUCHBAR_TAP_MENU], taps[TOUCHBAR_TAP_DROPPED], source_names[source],
            iqs323_task_read_diagnostics().c_str());
  recorded_taps = 0;
  return true;
}

// Counts `taps` taps; true if one was the TOUCHBAR_RECALIBRATION_TAPS-th
static bool count_taps(touchbar_tap_source_t source, uint16_t taps) {
  bool fired = false;
  while (taps-- > 0) {
    if (count_tap(source)) fired = true;
  }
  return fired;
}

// A recalibration fixes a pad drifted off its LTA; with every pad on it, there is nothing to fix
#define TOUCHBAR_RECALIBRATION_MIN_DRIFT_PERCENT 5

static void recalibrate_if_a_pad_drifted(void) {
  const int drift = iqs323_task_read_largest_pad_drift_percent();
  if (drift >= 0 && drift < TOUCHBAR_RECALIBRATION_MIN_DRIFT_PERCENT) {
    Log_error("Touch bar: recalibration skipped, every pad within %d%% of its LTA", drift + 1);
    return;
  }
  iqs323_task_reinit();
}

static void count_taps_and_recalibrate_if_too_many(touchbar_tap_source_t source, uint16_t taps) {
  if (!count_taps(source, taps)) return;
  wait_for_touchbar_release();
  recalibrate_if_a_pad_drifted();
}

// The menu tap that fires it may start a hold to confirm, which reads only select_down until it ends, so
// the recalibration waits for a later read with the bar released, or the menu's end
static bool menu_recalibration_pending = false;
static uint32_t menu_recalibration_pending_ms = 0;

static void count_menu_touches(void) {
  if (!count_taps(TOUCHBAR_TAP_MENU, iqs323_task_take_touch_count())) return;
  menu_recalibration_pending = true;
  menu_recalibration_pending_ms = millis();
}

static void recalibrate_after_menu_tap_if_released(bool menu_ending) {
  if (!menu_recalibration_pending) return;
  if (menu_ending) {
    wait_for_touchbar_release();
  } else {
    touchbar_snapshot_t snap;
    iqs323_task_read_snapshot(&snap);
    const bool touched = snap.ch0_touch || snap.ch1_touch || snap.ch2_touch;
    if (touched && millis() - menu_recalibration_pending_ms < TOUCHBAR_RELEASE_WAIT_MS) return;
  }
  menu_recalibration_pending = false;
  recalibrate_if_a_pad_drifted();
}

// Single dispatch point for the resolved navigation intent. Returns false if the screen needs no
// fetching: the menu closed, with the current image back up.
static bool dispatch_touchbar_intent(const touchbar_resolution_t &resolved, touchbar_tap_source_t source) {
  // The touches since the last count: this tap's, others with it (at least one: a wake stub can miss it)
  if (resolved.intent != touchbar_intent_t::NONE) {
    const uint16_t touches = iqs323_task_take_touch_count();
    count_taps_and_recalibrate_if_too_many(source, touches > 0 ? touches : 1);
  }
  if (resolved.intent != touchbar_intent_t::NONE && !menu_tutorial_done(touchbar_menu_controls)) {
    Log_info("Touch bar used before its tutorial - showing it");
    menu_open_tutorial(touchbar_menu_controls);
    return true;
  }
  if (resolved.intent != touchbar_intent_t::NONE) stay_awake_for_touchbar = true;
  has_pending_indicator = false;
  switch (resolved.intent) {
  case touchbar_intent_t::BACK:
    // The API request asks the server for the previous screen
    show_touchbar_indicator(TOUCHBAR_LEFT);
    Log_info(resolved.held ? "Back button hold" : "Back button tapped");
    special_function = SF_REWIND;
    special_function_chosen = true;
    break;
  case touchbar_intent_t::NEXT:
    // The API request gets the next screen
    show_touchbar_indicator(TOUCHBAR_RIGHT);
    Log_info(resolved.held ? "Next button hold" : "Next button tapped");
    break;
  case touchbar_intent_t::MIDDLE:
    if (!resolved.held) {
      Log_info("Middle button tapped - opening the menu");
      if (!menu_open(touchbar_menu_controls)) {
        if (touchbar_locked()) goToSleep(); // taps would be ignored
        return false;
      }
      if (staying_awake) showWakeLogo(); // over the menu
      break;
    }
    show_touchbar_indicator(TOUCHBAR_MIDDLE);
    Log_info("Middle button hold");
    // TODO: CH1 hold was previously reserved for an OTG toggle feature -
    // not implemented yet. See otg_state/otg_turn_on()/otg_turn_off().
    break;
  case touchbar_intent_t::NONE:
  default:
    break;
  }
  return true;
}

// The intent of the first touch started since the last call, as a tap
static touchbar_intent_t take_tap_intent(void) {
  uint8_t starts = iqs323_task_take_touch_starts();
  if (starts & (1 << 0)) return touchbar_intent_t::BACK;
  if (starts & (1 << 2)) return touchbar_intent_t::NEXT;
  if (starts & (1 << 1)) return touchbar_intent_t::MIDDLE;
  return touchbar_intent_t::NONE;
}

static bool refresh_is_due(uint32_t screen_shown_ms, uint32_t refresh_s) {
  return refresh_s > 0 && (millis() - screen_shown_ms) / 1000 >= refresh_s;
}

// The next tap, or NONE once TOUCHBAR_STAY_AWAKE_MS pass without a touch or a refresh of refresh_s (0: none)
// comes due. Touches from before the call don't count. For streaming mode.
static touchbar_intent_t wait_for_tap(uint32_t screen_shown_ms, uint32_t refresh_s) {
  iqs323_task_take_touch_starts();
  count_taps_and_recalibrate_if_too_many(TOUCHBAR_TAP_DROPPED, iqs323_task_take_touch_count());
  touchbar_intent_t intent = touchbar_intent_t::NONE;
  uint32_t last_touch_ms = millis();
  while (intent == touchbar_intent_t::NONE && millis() - last_touch_ms < TOUCHBAR_STAY_AWAKE_MS &&
         !refresh_is_due(screen_shown_ms, refresh_s)) {
    delay(20);
    touchbar_snapshot_t snap;
    iqs323_task_read_snapshot(&snap);
    if (snap.ch0_touch || snap.ch1_touch || snap.ch2_touch) last_touch_ms = millis(); // a hold counts too
    intent = take_tap_intent();
  }
  if (millis() - last_touch_ms >= TOUCHBAR_STAY_AWAKE_MS) {
    Log_info("No touches for %d s", TOUCHBAR_STAY_AWAKE_MS / 1000);
  }
  return intent;
}

void process_iqs323_data(void) {
  if (touchbar_locked()) {
    touchbar_locked_wake();
    return;
  }
  touchbar_resolution_t resolved = touchbar_resolve_intent();
  // The menu closed before the wake went online: a tap from here goes on with the wake like the
  // one that woke the device
  touchbar_tap_source_t source = TOUCHBAR_TAP_WAKE;
  while (!dispatch_touchbar_intent(resolved, source)) {
    Log_info("Menu closed - staying awake %d s for a touch bar tap", TOUCHBAR_STAY_AWAKE_MS / 1000);
    iqs323_task_set_streaming_mode(true);
    resolved = {wait_for_tap(0, 0), false};
    source = TOUCHBAR_TAP_AWAKE;
    iqs323_task_set_streaming_mode(false);
    if (resolved.intent == touchbar_intent_t::NONE) goToSleep();
  }
}

void touchbar_stay_awake(void (*show_screen)(void)) {
  if (!stay_awake_for_touchbar) return;
  Log_info("Staying awake %d s for more touch bar taps", TOUCHBAR_STAY_AWAKE_MS / 1000);
  staying_awake = true;
  iqs323_task_set_streaming_mode(true);
  uint32_t screen_shown_ms = millis();
  // A short refresh (e.g. the server's "Catching you up" screen) comes due while still awake
  uint32_t refresh_s = refreshInterval.seconds();
  while (true) {
    touchbar_intent_t intent = wait_for_tap(screen_shown_ms, refresh_s);
    if (intent == touchbar_intent_t::NONE && !refresh_is_due(screen_shown_ms, refresh_s)) break;
    special_function = SF_NONE;
    special_function_chosen = false;
    if (intent != touchbar_intent_t::NONE) {
      bool fetch_screen = dispatch_touchbar_intent({intent, false}, TOUCHBAR_TAP_AWAKE);
      iqs323_task_set_streaming_mode(true); // the menu turns it off when it closes
      if (!fetch_screen) continue;
    } else {
      Log_info("Refresh of %u s due while awake - fetching the screen", (unsigned)refresh_s);
      has_pending_indicator = false; // no known tap location, so skip the indicator arrow
    }
    show_screen();
    screen_shown_ms = millis();
    refresh_s = refreshInterval.seconds();
  }
  staying_awake = false;
  iqs323_task_set_streaming_mode(false);
}

bool touchbar_poll_ship_check(void) {
  if (touchbar_locked()) return false;
  static TouchbarHoldTracker middle_hold(1 << 1, TOUCHBAR_SHIP_CHECK_HOLD_MS);
  touchbar_snapshot_t snap;
  iqs323_task_read_snapshot(&snap);
  if (!middle_hold.poll(snap.ch1_touch ? 1 << 1 : 0)) return false;
  Log_info("Middle button held in the setup portal - opening the ship check");
  menu_run_ship_check(touchbar_menu_controls, touchbar_ship_check);
  Log_info("Ship check: timeout - back to the setup portal");
  return true;
}

bool touchbar_has_pending_indicator(void) { return has_pending_indicator; }

void touchbar_redraw_pending_indicator(void) {
  if (has_pending_indicator) {
    display_draw_touchbar_indicator(pending_indicator_side);
    has_pending_indicator = false;
  }
}

void touchbar_log_wake_stub_status(void) {
  Log_info("wakeup_stub_iqs_status.status: 0x%02X 0x%02X", wakeup_stub_iqs_status.status[0],
           wakeup_stub_iqs_status.status[1]);
  Log_info("wakeup_stub_iqs_status.gestures: 0x%02X 0x%02X", wakeup_stub_iqs_status.gestures[0],
           wakeup_stub_iqs_status.gestures[1]);
  Log_info("wakeup_stub_iqs_status.slider_cords: 0x%02X 0x%02X", wakeup_stub_iqs_status.slider_cords[0],
           wakeup_stub_iqs_status.slider_cords[1]);
  Log_info("wakeup_stub_iqs_status.ch0_cnts: 0x%02X 0x%02X 0x%02X 0x%02X", wakeup_stub_iqs_status.ch0_cnts[0],
           wakeup_stub_iqs_status.ch0_cnts[1], wakeup_stub_iqs_status.ch0_cnts[2], wakeup_stub_iqs_status.ch0_cnts[3]);
  Log_info("wakeup_stub_iqs_status.ch1_cnts: 0x%02X 0x%02X 0x%02X 0x%02X", wakeup_stub_iqs_status.ch1_cnts[0],
           wakeup_stub_iqs_status.ch1_cnts[1], wakeup_stub_iqs_status.ch1_cnts[2], wakeup_stub_iqs_status.ch1_cnts[3]);
  Log_info("wakeup_stub_iqs_status.ch2_cnts: 0x%02X 0x%02X 0x%02X 0x%02X", wakeup_stub_iqs_status.ch2_cnts[0],
           wakeup_stub_iqs_status.ch2_cnts[1], wakeup_stub_iqs_status.ch2_cnts[2], wakeup_stub_iqs_status.ch2_cnts[3]);
}

void touchbar_start(esp_sleep_wakeup_cause_t wakeup_reason, bool gpio_wakeup) {
  // Only sleep wakes and deliberate restarts (e.g. OTA) keep the lock: better unlocked than locked out
  const esp_reset_reason_t reset_reason = esp_reset_reason();
  if (reset_reason != ESP_RST_DEEPSLEEP && reset_reason != ESP_RST_SW && touchbar_locked()) {
    Log_info("Reset (reason %d) - unlocking the touch bar", (int)reset_reason);
    preferences.remove(PREFERENCES_TOUCHBAR_LOCKED_KEY);
  }

  // Notify IQS323 task about wakeup type BEFORE starting the task
  if (gpio_wakeup) {
    Log_info("GPIO wakeup detected (%d) - using wake stub data", wakeup_reason);
    iqs323_task_notify_gpio_wakeup(true);
  } else {
    Log_info("Non-GPIO wakeup (%d)", wakeup_reason);
  }

  // Start IQS323 task manager
  if (!iqs323_task_init(NULL)) {
    Log_error("IQS323 Task: Failed to start - rebooting");
    delay(1000);
    ESP.restart();
  }

  // Wait for IQS323 initialization to complete
  if (!iqs323_task_wait_ready(5000)) {
    Log_error("IQS323 Task: Initialization timeout - rebooting");
    delay(1000);
    ESP.restart();
  }

  if (gpio_wakeup) {
    process_iqs323_data();
  }
}

#endif // BOARD_TRMNL_X
