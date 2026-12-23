#pragma once

// TRMNL X QA: up to 30 panel power-ups, FAIL at the first one over 60 s to power good
// or when the tries pass 3 minutes in all.
// Returns true on PASS; the result stays on screen and goes to the server log.
bool checkPanelPower(void);

// Logs the panel power chip's (TPS65185) fault flags after a failed bbep.einkPower(1); takes about 2.4 s
void logPanelPowerFaults(void);

// Override per build, e.g. PLATFORMIO_BUILD_FLAGS='-D QA_NETWORK_SSID=\"MY_QA\"' pio run -e TRMNL_X
#ifndef QA_NETWORK_SSID
#define QA_NETWORK_SSID "TRMNL_QA"
#endif
