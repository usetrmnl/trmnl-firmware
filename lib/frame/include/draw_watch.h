#pragma once

#include <Arduino.h>

// Temporary: reports how the panel and battery power held up during each screen update, and updates cut off by
// a reset, to track down half-drawn screens.

void drawWatchBegin(bool fast);
void drawWatchPanelOn(void);
void drawWatchRefreshBegin(void);
void drawWatchPoll(bool panel_power_good); // call all through the refresh
void drawWatchRefreshEnd(void);
void drawWatchPanelFailed(void); // panel power never came on; call before turning it off
void drawWatchEnd(void);

void drawWatchCheck(void); // call at boot, before the first draw
String drawWatchDiagnostics(void);
void drawWatchReported(void);
