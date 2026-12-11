#include "button.h"

#include <Arduino.h>
#include <ArduinoLog.h>
#include <WifiCaptive.h>
#include <bl.h>
#include <board_config.h>
#include <config.h>
#include <globals.h>
#include <message_screens.h>
#include <misc/buzzer.h>

#include "trmnl_log.h"

// hold_dialog: from BUTTON_HOLD_PROGRESS_STEP into the press, fill a progress bar one step a second;
// once it's full (BUTTON_HOLD_TIME), show what releasing or holding on will do
static unsigned long wait_for_button_release(unsigned long start_time, bool hold_dialog) {
  const int steps = BUTTON_HOLD_TIME / BUTTON_HOLD_PROGRESS_STEP;
  int shown = 0; // progress bar steps drawn
  pinMode(pDevice->interrupt_pin, INPUT);
  while (digitalRead(pDevice->interrupt_pin) == LOW && millis() - start_time < BUTTON_SOFT_RESET_TIME) {
    // A step's refresh runs on while the button is read: the next waits for it (and may skip ahead)
    if (hold_dialog && !display_button_hold_progress_busy()) {
      int due = min((int)((millis() - start_time) / BUTTON_HOLD_PROGRESS_STEP), steps);
      if (shown == steps) { // the full bar has been seen
        display_end_button_hold_progress();
        display_show_button_hold_dialog(); // blocks for the refresh; the button is read again after it
        hold_dialog = false;
      } else if (due > shown) {
        shown = due;
        display_show_button_hold_progress(shown, steps);
      }
    }
    delay(10);
  }
  display_end_button_hold_progress(); // waits for a step still refreshing; a no-op if none was drawn
  if (millis() - start_time >= BUTTON_SOFT_RESET_TIME) {
    buzzer().beepPattern(3, 100, 100);
  }
  return millis() - start_time;
}

static ButtonPressResult classify_press_duration(unsigned long duration) {
  if (duration >= BUTTON_SOFT_RESET_TIME) {
    Log_info("Button time=%lu detected extra-long press", duration);
    return SoftReset;
  } else if (duration > BUTTON_HOLD_TIME) {
    Log_info("Button time=%lu detected long press", duration);
    return LongPress;
  } else if (duration > BUTTON_MEDIUM_HOLD_TIME) {
    Log_info("Button time=%lu detected long press", duration);
    return DoubleClick;
  }
  return NoAction;
}

static ButtonPressResult wait_for_second_press(unsigned long start_time, bool hold_dialog) {
  auto release_time = millis();

  while (millis() - release_time < BUTTON_DOUBLE_CLICK_WINDOW) {
    if (digitalRead(pDevice->interrupt_pin) == LOW) {
      auto second_press_start = millis();
      auto second_duration = wait_for_button_release(second_press_start, hold_dialog);

      ButtonPressResult long_press_result = classify_press_duration(second_duration);
      if (long_press_result != NoAction) {
        return long_press_result;
      }

      Log_info("Button time=%lu detected double-click", millis() - start_time);
      return DoubleClick;
    }
    delay(10);
  }

  return ShortPress;
}

static ButtonPressResult classify_button_presses(bool hold_dialog) {
  auto time_start = millis();
  Log_info("Button time=%lu: start", time_start);
  pinMode(pDevice->interrupt_pin, INPUT);
  if (digitalRead(pDevice->interrupt_pin) == HIGH) {
    if (time_start < 2000) {
      Log_info("Button: already released at start (GPIO wakeup), waiting for second press");
      return wait_for_second_press(time_start, hold_dialog);
    } else {
      Log_info("Button: waiting for button press");
      while (digitalRead(pDevice->interrupt_pin) == HIGH) {
        delay(10);
      }
      time_start = millis();
    }
  }

  auto press_duration = wait_for_button_release(time_start, hold_dialog);

  ButtonPressResult long_press_result = classify_press_duration(press_duration);
  if (long_press_result != NoAction) {
    return long_press_result;
  }

  if (press_duration > 50) {
    Log_info("Button: first press detected, waiting for second press");
    return wait_for_second_press(time_start, hold_dialog);
  }

  return NoAction;
}

ButtonPressResult read_button_presses(bool hold_dialog) {
  auto result = classify_button_presses(hold_dialog);
  if (result == ShortPress || result == DoubleClick) {
    buzzer().beep(100);
  }
  return result;
}

// Acts on the press read after a button wake: a long press opens the settings portal (the saved WiFi
// networks are kept), a soft-reset press forgets the device (does not return). Returns true for a double click, which
// runs the special function.
bool button_wake_act(ButtonPressResult button) {
  bool double_click = false;
  Log_info("GPIO wakeup (%d) -> button was read (%s)", wakeup_reason, ButtonPressResultNames[button]);
  switch (button) {
  case LongPress:
    Log_info("Settings portal requested");
    WifiCaptivePortal.requestPortal();
    break;
  case DoubleClick:
    double_click = true;
    break;
  case ShortPress:
  case NoAction:
    break;
  case SoftReset:
    resetDeviceCredentials();
  }
  Log_info("button handling end");
  return double_click;
}

// Loads the special function the server assigned into special_function and opens the WiFi portal for
// SF_ADD_WIFI. The others run with the next /api/display request.
void button_wake_run_special_function(void) {
  if (preferences.isKey(PREFERENCES_SF_KEY)) {
    Log.info("%s [%d]: SF saved. Reading...\r\n", __FILE__, __LINE__);
    special_function = (SPECIAL_FUNCTION)preferences.getUInt(PREFERENCES_SF_KEY, 0);
    Log.info("%s [%d]: Read special function - %d\r\n", __FILE__, __LINE__, special_function);
    switch (special_function) {
    case SF_IDENTIFY: {
      Log.info("%s [%d]: Identify special function...It will be handled with API ping...\r\n", __FILE__, __LINE__);
    } break;
    case SF_SLEEP: {
      Log.info("%s [%d]: Sleep special function...\r\n", __FILE__, __LINE__);
        // still in progress
    } break;
    case SF_ADD_WIFI: {
      Log.info("%s [%d]: Add WiFi function...\r\n", __FILE__, __LINE__);
      WifiCaptivePortal.startPortal();
    } break;
    case SF_RESTART_PLAYLIST: {
      Log.info("%s [%d]: Restart Playlist special function...It will be handled with API ping...\r\n", __FILE__,
               __LINE__);
    } break;
    case SF_REWIND: {
      Log.info("%s [%d]: Rewind special function...\r\n", __FILE__, __LINE__);
    } break;
    case SF_SEND_TO_ME: {
      Log.info("%s [%d]: Send to me special function...It will be handled with API ping...\r\n", __FILE__, __LINE__);
    } break;
    case SF_GUEST_MODE: {
      Log.info("%s [%d]: Guest Mode special function...It will be handled with API ping...\r\n", __FILE__, __LINE__);
    } break;
    default:
      break;
    }
  } else {
    Log_error("SF not saved");
  }
}
