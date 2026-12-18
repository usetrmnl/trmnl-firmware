#pragma once

#include <Arduino.h>
#include <display.h> // MSG

/**
 * @brief Function to show the image with message on the display
 * @param image_buffer pointer to the uint8_t image buffer
 * @param message_type type of message that will show on the screen
 * @return none
 */
void display_show_msg(uint8_t *image_buffer, MSG message_type, const char *message_text = nullptr);

/**
 * @brief Function to show the image with message on the display
 * @param image_buffer pointer to the uint8_t image buffer
 * @param message_type type of message that will show on the screen
 * @param friendly_id device friendly ID
 * @param id shows if ID exists
 * @param fw_version version of the firmaware
 * @param message additional message
 * @return none
 */
void display_show_msg(uint8_t *image_buffer, MSG message_type, String friendly_id, bool id, const char *fw_version,
                      String message);

void display_show_msg_qa(const float *voltage, const float *temperature, bool qa_result);

// A menu in a box over the middle of the current screen while the button is held (only boards with the OG's 7.5" black
// and white panel; no-ops on the rest). The last black stop on its rail is at what releasing the button now does:
// item 0 = special function, 1 = settings, 2 = reset (which doesn't wait for the release). The rail after it,
// step/steps of it filled, leads to the next item.
// The refresh runs on after it returns: draw the next step only once display_button_hold_busy() is false, and call
// display_end_button_hold() before anything else draws.
void display_show_button_hold(int item, int step, int steps);
bool display_button_hold_busy(void);
void display_end_button_hold(void);
