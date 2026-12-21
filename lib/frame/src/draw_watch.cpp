#include "draw_watch.h"

#include <Preferences.h>
#include <esp_system.h>
#include <trmnl_log.h>

#include "TCA9555.h"
#include "battery.h"
#include "pindefine.h"
#include "pmic.h"
#include "status.h"

extern TCA9555 expander1;

static const char *const PREFERENCES_NAMESPACE = "data";
static const char *const UNFINISHED_DRAW_KEY = "unfinished_draw";
static const uint32_t BATTERY_INTERVAL_MS = 1000;
static const uint32_t PMIC_FAULT_MS = 20; // the PMIC flags a fault 16 ms after the voltage drops
// 0x1D and 0x1E: fault flags. 0x16: setPmic() writes 0xD8; it reads 0x19 after the PMIC lost its 12 V input.
static const uint8_t PMIC_REGISTERS[] = {0x1D, 0x1E, 0x16};

struct UnfinishedDraw {
  uint16_t battery_mv;
  uint8_t usb;
  uint8_t fast;
  uint8_t panel_on;
};

static UnfinishedDraw unfinished_draw;

// Times are in ms since the panel power came on; battery voltages are 0 when the gauge gave no reading
struct Refresh {
  bool started;
  bool active;
  bool power_dropped;
  bool power_low;
  uint32_t start_ms; // millis()
  uint32_t last_poll_ms;
  uint32_t last_battery_ms;
  uint32_t duration_ms;
  uint32_t drop_ms; // first drop
  uint32_t low_ms;  // total over all drops
  uint16_t battery_before_mv;
  uint16_t battery_min_mv; // during the refresh
  int16_t battery_min_ma;
  uint32_t battery_min_ms;
  uint16_t battery_after_mv;
  uint16_t battery_fail_mv; // when the panel power dropped or did not come on
  int16_t battery_fail_ma;
  bool pmic_late_read;
  int16_t pmic[sizeof(PMIC_REGISTERS)];      // -1 when not read
  int16_t pmic_late[sizeof(PMIC_REGISTERS)]; // PMIC_FAULT_MS after a drop
};

static Refresh refresh;

RTC_DATA_ATTR static char interrupted_report[192] = {0};
RTC_DATA_ATTR static char draw_report[576] = {0};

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

static uint16_t readBatteryMv(void) {
  BatteryStatus battery = batteryRead();
  return battery.valid ? battery.voltage_mV : 0;
}

static void readPmic(int16_t *values) {
  for (size_t i = 0; i < sizeof(PMIC_REGISTERS); i++) {
    uint8_t value;
    if (readPmicRegister(PMIC_REGISTERS[i], &value, 1) == DONE) values[i] = value;
  }
}

static void readPmicLate(void) {
  refresh.pmic_late_read = true;
  readPmic(refresh.pmic_late);
}

static void recordFailure(void) {
  readPmic(refresh.pmic); // first: the fault may clear
  BatteryStatus battery = batteryRead();
  if (!battery.valid) return;
  refresh.battery_fail_mv = battery.voltage_mV;
  refresh.battery_fail_ma = battery.current_mA;
}

void drawWatchBegin(bool fast) {
  refresh = {};
  for (size_t i = 0; i < sizeof(PMIC_REGISTERS); i++)
    refresh.pmic[i] = refresh.pmic_late[i] = -1;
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
  refresh.battery_before_mv = readBatteryMv();
}

void drawWatchRefreshBegin(void) {
  refresh.started = refresh.active = true;
  refresh.start_ms = millis();
}

void drawWatchPoll(bool panel_power_good) {
  if (!refresh.active) return;
  uint32_t now = millis() - refresh.start_ms;
  if (!panel_power_good && refresh.power_low) refresh.low_ms += now - refresh.last_poll_ms;
  if (!panel_power_good && !refresh.power_dropped) {
    refresh.power_dropped = true;
    refresh.drop_ms = now;
    recordFailure();
  } else if (refresh.power_dropped && !refresh.pmic_late_read && now - refresh.drop_ms >= PMIC_FAULT_MS) {
    readPmicLate();
  }
  refresh.power_low = !panel_power_good;
  refresh.last_poll_ms = now;
  if (now - refresh.last_battery_ms >= BATTERY_INTERVAL_MS) {
    refresh.last_battery_ms = now;
    BatteryStatus battery = batteryRead();
    if (battery.valid && (!refresh.battery_min_mv || battery.voltage_mV < refresh.battery_min_mv)) {
      refresh.battery_min_mv = battery.voltage_mV;
      refresh.battery_min_ma = battery.current_mA;
      refresh.battery_min_ms = now;
    }
  }
}

void drawWatchRefreshEnd(void) {
  refresh.duration_ms = millis() - refresh.start_ms;
  refresh.active = false;
  if (!refresh.power_dropped) {
    readPmic(refresh.pmic); // to compare with the failures
  } else if (!refresh.pmic_late_read) {
    readPmicLate();
  }
}

void drawWatchPanelFailed(void) { recordFailure(); }

static String pmicMembers(const char *prefix, const int16_t *values) {
  String text;
  for (size_t i = 0; i < sizeof(PMIC_REGISTERS); i++) {
    char member[40];
    snprintf(member, sizeof(member), ", %s_%02x=\"0x%02X\"", prefix, PMIC_REGISTERS[i], values[i]);
    if (values[i] >= 0) text += member;
  }
  return text;
}

static void reportDraw(void) {
  refresh.battery_after_mv = readBatteryMv();
  const char *result = !refresh.started ? "skipped" : refresh.power_dropped ? "power_drop" : "ok";
  String text = String("panel_draw=") + result + ", panel_mode=" + (unfinished_draw.fast ? "fast" : "full") +
                ", panel_usb=" + (expander1.read1(EXP1_CHARGER_pg) == LOW ? 1 : 0);
  if (refresh.started) text += ", panel_refresh_ms=" + String(refresh.duration_ms);
  if (refresh.power_dropped) {
    text += ", panel_drop_ms=" + String(refresh.drop_ms) + ", panel_low_ms=" + String(refresh.low_ms);
  }
  if (refresh.battery_before_mv) text += ", panel_battery_before_mv=" + String(refresh.battery_before_mv);
  if (refresh.battery_min_mv) {
    text += ", panel_battery_min_mv=" + String(refresh.battery_min_mv) +
            ", panel_battery_min_ma=" + String(refresh.battery_min_ma) +
            ", panel_battery_min_ms=" + String(refresh.battery_min_ms);
  }
  if (refresh.battery_fail_mv) {
    text += ", panel_battery_fail_mv=" + String(refresh.battery_fail_mv) +
            ", panel_battery_fail_ma=" + String(refresh.battery_fail_ma);
  }
  if (refresh.battery_after_mv) text += ", panel_battery_after_mv=" + String(refresh.battery_after_mv);
  text += pmicMembers("panel_pmic", refresh.pmic) + pmicMembers("panel_pmic_late", refresh.pmic_late);
  strlcpy(draw_report, text.c_str(), sizeof(draw_report));
  if (!refresh.started || refresh.power_dropped) Log_error("Display update failed: %s", draw_report);
}

void drawWatchEnd(void) {
  Preferences prefs;
  if (prefs.begin(PREFERENCES_NAMESPACE, false)) prefs.remove(UNFINISHED_DRAW_KEY);
  prefs.end();
  reportDraw();
}

void drawWatchCheck(void) {
  Preferences prefs;
  if (prefs.begin(PREFERENCES_NAMESPACE, false) && prefs.isKey(UNFINISHED_DRAW_KEY)) {
    UnfinishedDraw draw = {};
    prefs.getBytes(UNFINISHED_DRAW_KEY, &draw, sizeof(draw));
    snprintf(interrupted_report, sizeof(interrupted_report),
             "draw_interrupted=\"%s\", draw_stage=%s, draw_mode=%s, draw_battery_mv=%u, draw_usb=%u, "
             "draw_boot_battery_mv=%u",
             resetReason().c_str(), draw.panel_on ? "refresh" : "load", draw.fast ? "fast" : "full", draw.battery_mv,
             draw.usb, batteryRead().voltage_mV);
    Log_error("Display update interrupted: %s", interrupted_report);
    prefs.remove(UNFINISHED_DRAW_KEY);
  }
  prefs.end();
}

String drawWatchDiagnostics(void) {
  String text = interrupted_report;
  if (interrupted_report[0] && draw_report[0]) text += ", ";
  return text + draw_report;
}

void drawWatchReported(void) { interrupted_report[0] = draw_report[0] = '\0'; }
