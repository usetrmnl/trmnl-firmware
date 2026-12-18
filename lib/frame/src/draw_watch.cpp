#include "draw_watch.h"

#include <Preferences.h>
#include <esp_system.h>
#include <trmnl_log.h>

#include "battery.h"

static const char *const PREFERENCES_NAMESPACE = "data";
static const char *const UNFINISHED_DRAW_KEY = "unfinished_draw";

struct UnfinishedDraw {
  uint16_t battery_mv;
  uint8_t usb;
  uint8_t fast;
  uint8_t panel_on;
};

static UnfinishedDraw unfinished_draw;

RTC_DATA_ATTR static char report[192] = {0};

static void saveUnfinishedDraw(void) {
  Preferences prefs;
  if (!prefs.begin(PREFERENCES_NAMESPACE, false) ||
      prefs.putBytes(UNFINISHED_DRAW_KEY, &unfinished_draw, sizeof(unfinished_draw)) != sizeof(unfinished_draw)) {
    Log_error("Could not save the draw marker; a reset during this draw will not be reported");
  }
  prefs.end();
}

static String resetReason(void) {
  esp_reset_reason_t reason = esp_reset_reason();
  switch (reason) {
  case ESP_RST_BROWNOUT:
    return "ESP_RST_BROWNOUT";
  case ESP_RST_POWERON:
    return "ESP_RST_POWERON";
  case ESP_RST_PANIC:
    return "ESP_RST_PANIC";
  case ESP_RST_INT_WDT:
    return "ESP_RST_INT_WDT";
  case ESP_RST_TASK_WDT:
    return "ESP_RST_TASK_WDT";
  case ESP_RST_WDT:
    return "ESP_RST_WDT";
  case ESP_RST_SW:
    return "ESP_RST_SW";
  default:
    return String((int)reason);
  }
}

void drawWatchBegin(bool fast) {
  BatteryStatus battery = batteryRead();
  unfinished_draw = {};
  unfinished_draw.battery_mv = battery.voltage_mV;
  unfinished_draw.usb = battery.power_good;
  unfinished_draw.fast = fast;
  saveUnfinishedDraw();
}

void drawWatchPanelOn(void) {
  unfinished_draw.panel_on = true;
  saveUnfinishedDraw();
}

void drawWatchEnd(void) {
  Preferences prefs;
  if (prefs.begin(PREFERENCES_NAMESPACE, false)) prefs.remove(UNFINISHED_DRAW_KEY);
  prefs.end();
}

void drawWatchCheck(void) {
  Preferences prefs;
  if (prefs.begin(PREFERENCES_NAMESPACE, false) && prefs.isKey(UNFINISHED_DRAW_KEY)) {
    UnfinishedDraw draw = {};
    prefs.getBytes(UNFINISHED_DRAW_KEY, &draw, sizeof(draw));
    snprintf(report, sizeof(report),
             "draw_interrupted=\"%s\", draw_stage=%s, draw_mode=%s, draw_battery_mv=%u, draw_usb=%u, "
             "draw_boot_battery_mv=%u",
             resetReason().c_str(), draw.panel_on ? "refresh" : "load", draw.fast ? "fast" : "full", draw.battery_mv,
             draw.usb, batteryRead().voltage_mV);
    Log_error("Display update interrupted: %s", report);
    prefs.remove(UNFINISHED_DRAW_KEY);
  }
  prefs.end();
}

String drawWatchDiagnostics(void) { return report; }

void drawWatchReported(void) { report[0] = '\0'; }
