#pragma once

// TRMNL X board QA. With a USB host attached, waits 5 s for the flasher to send PANEL_CHECK_COMMAND, then runs
// up to 30 panel power-ups: FAIL at the first one over 60 s to power good, or past 3 minutes in all.
void runPanelPowerCheckIfRequested(void);

#define PANEL_CHECK_COMMAND "panel_check"
