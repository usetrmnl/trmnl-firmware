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

// Shows "Release button to open settings. / Keep holding to soft reset." on a white screen (TRMNL OG
// only; a no-op elsewhere)
void display_show_button_hold_dialog(void);

// The button hold progress bar (TRMNL OG only; no-ops elsewhere): a pill at the bottom center of the
// current screen, step/steps of it filled. The refresh runs on after it returns: draw the next step
// only once display_button_hold_progress_busy() is false, and end with
// display_end_button_hold_progress() before anything else draws.
void display_show_button_hold_progress(int step, int steps);
bool display_button_hold_progress_busy(void);
void display_end_button_hold_progress(void);
