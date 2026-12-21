#ifndef DISPLAY_H
#define DISPLAY_H

#include <Arduino.h>

#include "image_draw.h"
#ifndef _NO_DEV_CONFIG_
#include "config.h"
#endif
#include "x_hardware.h" // the TRMNL X IO expander functions were declared here; existing callers rely on it

// Direct-drive FastEPD panels keep independent current, previous and scratch buffers.
// The IT8951 controller owns its own frame state and needs a different restore path.
#if defined(PARALLEL_EPD) && !defined(BOARD_SEEED_RETERMINAL_E1003) && defined(TRMNL_PARTIAL_REFRESH)
#define TRMNL_FASTEPD_PARTIAL
#endif

enum MSG {
  NONE,
  FRIENDLY_ID,
  OTG_TURNED_ON,
  OTG_TURNED_OFF,
  MODEM_FLASHING,
  MODEM_FLASH_FAILED,
  READY_TO_SHIP,
  SHIPPING_MODE,
  WIFI_CONNECT,
  WIFI_FAILED,
  WIFI_WEAK,
  WIFI_INTERNAL_ERROR,
  WIFI_IMAGE_TIMEOUT,
  API_ERROR,
  API_SIZE_ERROR,
  API_UNABLE_TO_CONNECT,
  API_SETUP_FAILED,
  API_IMAGE_DOWNLOAD_ERROR,
  API_FIRMWARE_UPDATE_ERROR,
  FW_UPDATE,
  QA_START,
  FW_UPDATE_FAILED,
  FW_UPDATE_SUCCESS,
  MSG_FORMAT_ERROR,
  MSG_TOO_BIG,
  MAC_NOT_REGISTERED,
  TEST,
  FILL_WHITE,
  WIFI_RETRY_LIMIT,
  CAPTIVE_WIFI_TIMEOUT,
  IMAGE_DOWNLOAD_FAILED,
  PANEL_POWER_CHECKING,
  PANEL_POWER_RESULT,
};

typedef struct theBrand {
  char name[16];
  char api_url[128];
  uint8_t u8Images[3952];
} BRAND;

/**
 * @brief Function to init the display
 * @param none
 * @return none
 */
void display_init(void);

#ifdef BOARD_TRMNL_X
/**
 * @brief Sets how long FastEPD waits for panel power good; 0 = the firmware default (60 s)
 */
void display_set_power_good_timeout_ms(uint32_t ms);
#endif

#if defined(TRMNL_FASTEPD_PARTIAL) && defined(TRMNL_VERIFIED_PARTIAL_REFRESH)
bool display_can_skip_verified();
#endif

/**
 * @brief Function to reset the display
 * @param none
 * @return none
 */
void display_reset(void);

/**
 * @brief Function to read the display height
 * @return uint16_t - height of display in pixels
 */
uint16_t display_height();

/**
 * @brief Function to read the display width
 * @return uint16_t - width of display in pixels
 */
uint16_t display_width();

/**
 * @brief Function to show the image on the display
 * @param image_buffer pointer to the uint8_t image buffer
 * @param playlistFrame allow an opt-in FastEPD build to compare this image with the previous playlist frame
 * @return Shown only after a successful update or a verified identical frame
 */
ImageDrawResult display_show_image(uint8_t *image_buffer, int data_size, bool bWait, bool bSkipClear = false,
                                   bool playlistFrame = false);

/**
 * @brief Enable or disable light sleep at runtime
 * @param enabled true to enable light sleep, false to disable
 * @return none
 */
void display_set_light_sleep(uint8_t enabled);

/**
 * @brief Function to got the display to the sleep
 * @param none
 * @return none
 */
void display_sleep(void);

/**
 * @brief Function to wipe the display
 * @param none
 * @return none
 */
void display_wipe(void);

#endif
