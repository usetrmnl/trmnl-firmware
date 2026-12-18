#pragma once

// A menu in a box over the middle of the current screen while the button is held: Special function, Settings, Reset.
// The last black stop on its rail is at what releasing the button now does (the reset doesn't wait for the release),
// and the rail fills toward the next one. Only boards with the OG's 7.5" black and white panel (EPD_75) show it; these
// are no-ops on the rest.

// Draws the menu for a press held this many ms, if that changes it: nothing before BUTTON_MEDIUM_HOLD_TIME. Call it
// while the button is held. The refresh runs on after it returns, so the button can be read meanwhile.
void hold_menu_update(unsigned long held);

// Ends the menu: waits for its refresh and frees the panel for other drawing. The box stays on the
// screen until something else is drawn.
void hold_menu_end(void);
