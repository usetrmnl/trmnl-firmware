#pragma once

#include <Arduino.h>

// Temporary: reports screen updates cut off by a reset, to track down suspected brownouts.

void drawWatchBegin(bool fast);
void drawWatchPanelOn(void);
void drawWatchEnd(void);

void drawWatchCheck(void); // call at boot, before the first draw
String drawWatchDiagnostics(void);
void drawWatchReported(void);
