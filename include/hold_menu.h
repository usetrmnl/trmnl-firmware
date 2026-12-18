#pragma once

// While the button is held, a box over the current image shows what releasing it does: Special function, Settings or
// Reset. Only on boards with the OG's 7.5" black and white panel (EPD_75).

// Draws the menu for a press held this many ms. Doesn't wait for the refresh.
void hold_menu_update(unsigned long held);

// Waits for the refresh and frees the panel. The box stays until something else is drawn.
void hold_menu_end(void);
