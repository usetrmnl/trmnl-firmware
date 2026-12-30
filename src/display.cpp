#include <Arduino.h>
#include <JPEGDEC.h>
#include <PNGdec.h>
#include <Preferences.h>
#include <WiFi.h>
#include <Wire.h>
#include <board_config.h>
#include <color_reduce.h>
#include <display.h>
#include <display_internal.h>
#include <display_widgets.h>
#include <epd_panel_rev.h>
#include <jpeg_render.h>
#include <png_render.h>
#include <power.h>
#include <preferences_persistence.h>
#include <refresh_interval.h>

#include "battery.h"
#include "config.h"
#include "displayed_image.h"
#include "messages.h"
#ifdef PARALLEL_EPD
FASTEPD bbep;
#else
BBEPAPER bbep;
#ifdef BOARD_TRMNL_FRAME
#include "frame.h"
#endif // BOARD_TRMNL_FRAME
#endif // !PARALLEL_EPD

#ifdef PARALLEL_EPD
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_sleep.h"

// clang-format off
// Slow X boards reach panel power good in up to ~54 s (60 s staging test, 11-29); the server can override it
static const uint32_t POWER_GOOD_TIMEOUT_DEFAULT_MS = 60000;

#ifdef BOARD_TRMNL_X
void display_set_power_good_timeout_ms(uint32_t ms) {
  bbep.setPowerTimeout(ms ? ms : POWER_GOOD_TIMEOUT_DEFAULT_MS);
}
#endif

// clang-format off
const uint8_t u8_graytable[] = {
/* 0 */  0, 0, 0, 0, 0, 0, 1, 1, 1, 
/* 1 */  0, 0, 1, 1, 1, 2, 2, 1, 1, 
/* 2 */  0, 0, 0, 0, 1, 2, 2, 1, 1,
/* 3 */  1, 1, 2, 2, 1, 1, 1, 1, 2, 
/* 4 */  0, 0, 0, 1, 2, 1, 1, 1, 2, 
/* 5 */  1, 2, 2, 2, 2, 1, 1, 1, 2, 
/* 6 */  0, 0, 1, 1, 2, 2, 1, 1, 2, 
/* 7 */  0, 1, 1, 2, 1, 1, 2, 1, 2, 
/* 8 */  0, 1, 1, 1, 2, 1, 2, 1, 2, 
/* 9 */  0, 1, 1, 1, 1, 2, 2, 1, 2, 
/* 10 */  1, 1, 1, 2, 1, 1, 1, 2, 2, 
/* 11 */  0, 0, 1, 2, 1, 1, 1, 2, 2, 
/* 12 */  0, 0, 0, 1, 2, 1, 1, 2, 2, 
/* 13 */  0, 0, 0, 0, 1, 2, 1, 2, 2, 
/* 14 */  0, 1, 1, 1, 2, 2, 2, 2, 2, 
/* 15 */  0, 0, 0, 0, 0, 0, 0, 0, 2
};
// clang-format on
#endif

#include <api-client/display.h>
#include <config.h>
#include <ctype.h> //iscntrl()
#include <globals.h>
#include <inttypes.h>
#include <trmnl_log.h>

#include "Group5.h"
#include "bmp.h"
#include "png_flip.h"

static bool bMissingClockFix = false; // saved from the server; used where FastEPD has the clock fix (TRMNL X)

#ifdef BB_EPAPER
static uint8_t bLightSleepWanted = 0;

static void display_apply_light_sleep(uint8_t enabled) {
#ifdef CMD_CS1_CS2
  bbep.setLightSleep(enabled, pDevice->epd_en_pin);
#else
  bbep.setLightSleep(enabled);
#endif
}

static uint32_t iPanelDraws = 0;
// The panel's draw count right after a live frame. While it still matches, the controller still holds that frame in
// its old-image memory and the live setup in its registers, so the next live frame sends neither again.
static uint32_t drawsAfterLiveFrame = UINT32_MAX;
uint32_t display_panel_draws(void) { return iPanelDraws; }

bool display_update_epaper(int refreshMode, bool wait, bool writePlane, uint8_t plane) {
  // Light sleep with the WiFi radio running is unsupported: it hangs a Gen2 and fakes button presses on an OG
  display_apply_light_sleep(bLightSleepWanted && WiFi.getMode() == WIFI_MODE_NULL);
#ifdef BOARD_TRMNL_FRAME
  FrameUpdate((uint8_t *)bbep.getBuffer(), (writePlane) ? REFRESH_FAST : REFRESH_FULL);
#else
  // Without a fast mode, bb_epaper would skip the init sequence, which also turns the panel's power back on
  if (refreshMode == REFRESH_FAST && !bbep.hasFastRefresh()) refreshMode = REFRESH_FULL;
  if (writePlane) {
    Log_info("Writing memory plane to EPD");
    bbep.writePlane(plane, false, refreshMode);
  }
  if (refreshMode == REFRESH_PARTIAL && !bCanDoPartial) {
    refreshMode = REFRESH_FAST;
    Log_info("Can't do partial refresh, no previous image");
  } else if (refreshMode == REFRESH_PARTIAL) {
    Log_info("Have valid previous image in EPD memory, doing partial refresh");
  }
  Log_info("bbep.refresh() with mode %d", refreshMode);
  bbep.refresh(refreshMode, wait);
  iPanelDraws++;
    // The next update can be a partial update because the current is 1-bpp and stays in the EPD RAM
  bCanDoPartial = (bbep.getPanelType() == dpList[pDevice->panel_set][iTempProfile].OneBit);
#endif // !BOARD_TRMNL_FRAME
  return true;
}

static void display_select_one_bit_panel(bool only_if_changed = false) {
#ifdef BOARD_TRMNL_FRAME
  (void)only_if_changed;
#else
  bool custom_pins = pDevice->epd_mosi_pin != 0 || pDevice->epd_sck_pin != 0;
  int one_bit = dpList[pDevice->panel_set][custom_pins ? iTempProfile : 0].OneBit;
  if (only_if_changed && bbep.getPanelType() == one_bit) {
    return;
  }
  drawsAfterLiveFrame = UINT32_MAX; // a fresh panel setup may not keep the controller's memory
  if (custom_pins) {
    bbep.setPanelType(one_bit);
    bbep.initIO(pDevice->epd_dc_pin, pDevice->epd_rst_pin, pDevice->epd_busy_pin, pDevice->epd_cs_pin,
                pDevice->epd_mosi_pin, pDevice->epd_sck_pin, 8000000);
  } else {
    bbep.begin(one_bit);
  }
#endif // !FRAME
}

// Message screens are 1-bit
void display_prepare_message(void) {
#ifdef BOARD_TRMNL_FRAME
  // The Frame keeps its 4-bit virtual surface (display_init) and draws messages into it
  if (!bbep.getBuffer()) {
    Log_info("Local framebuffer needs to be allocated");
    if (bbep.allocBuffer(false) != BBEP_SUCCESS) {
      Log_error("bbep.allocBuffer() failed!");
    }
  }
#else
  display_select_one_bit_panel(true);
  bbep.setMemoryMode(BBEP_MODE_1BPP); // use 1-bit mode to save memory
  // Always a buffer of its own: after a BMP, getBuffer() still points into the freed HTTP body
  // (draw_image's setBuffer)
  bbep.allocBuffer(false);
#endif // BOARD_TRMNL_FRAME
}

#endif // BB_EPAPER

/**
 * @brief Function to init the display
 * @param none
 * @return none
 */
void display_init(void) {
  if (pDevice == NULL) {
    hw_config_init(DEVICE_MODEL);
  }
  Log_info("dev module start");
  iTempProfile = preferences.getUInt(PREFERENCES_TEMP_PROFILE, TEMP_PROFILE_DEFAULT);
  Log_info("Saved temperature profile: %" PRIu32, iTempProfile);
  bMissingClockFix = preferences.getBool(PREFERENCES_MISSING_CLOCK_FIX, false);
  Log_info("Missing clock fix: %s", bMissingClockFix ? "on" : "off");
#ifdef BB_EPAPER
  Log_info("BB e-Paper init");
#ifdef WAVESHARE_PHOTOPAINTER
  Wire.begin(47, 48);
  Wire.beginTransmission(0x34); // AXP2101
  Wire.write(0x90);             // LDOS ON/OFF control
  Wire.write(0x8);              // turn on ALDO4
  Wire.endTransmission();
  Wire.beginTransmission(0x34);
  // set ALDO4 to 3.3V
  Wire.write(0x95);
  Wire.write(0x1c); // 3.3v
  Wire.endTransmission();
#endif // WAVESHARE_PHOTOPAINTER
#ifdef BOARD_SEEED_STICKY
// Special case for the Sticky - it shares the SPI bus with the uSD card, so the EPD CS line
// must be the only one active at a time
  pinMode(8, OUTPUT); // SD card CS (shared SPI with EPD)
  digitalWrite(8, 1); // SD CS disabled
  pinMode(47, OUTPUT);
  digitalWrite(47, 1); // enable EPD power
  pinMode(10, OUTPUT); // SD card enable (if it's powered down, the SPI bus may be blocked)
  digitalWrite(10, 1);
#endif // BOARD_SEEED_STICKY

#ifdef BOARD_ZECTRIX_NOTE4
  pinMode(6, OUTPUT); // EPD power enable
  pinMode(17, OUTPUT); // Battery LDO enable
  digitalWrite(6, HIGH);
  digitalWrite(17, HIGH);
#endif // BOARD_ZECTRIX_NOTE4

    // Read the panel ID after any board-specific power/CS setup, but before bb_epaper takes over the SPI pins.
    // Only on the first call: the bit-banged read detaches SCK/MOSI from the SPI peripheral, and
    // SPI.begin() is a no-op once the bus is running, so a second read would leave the panel unreachable.
  static bool panel_rev_read = false;
  if (!panel_rev_read) {
    panel_rev = get_panel_rev();
    panel_rev_read = true;
    Log_info("Panel ID = 0x%08x\n", panel_rev);
  }
  if (strcmp(DEVICE_MODEL, "xiao_epaper_mini") == 0 && panel_rev == 0x40000000) {
    // New 4.26" panel needs a different ePaper configuration
    Log_info("Detected newer 4.26 inch panel type; switching profiles...");
    hw_config_init("xiao_epaper_mini_b");
  }
  if (pDevice->epd_mosi_pin != 0 || pDevice->epd_sck_pin != 0) {
    bbep.setPanelType(dpList[pDevice->panel_set][iTempProfile].OneBit); // must be set BEFORE calling initio
    bbep.initIO(pDevice->epd_dc_pin, pDevice->epd_rst_pin, pDevice->epd_busy_pin, pDevice->epd_cs_pin,
                pDevice->epd_mosi_pin, pDevice->epd_sck_pin, 8000000);
  } else { // it's a pre-defined PCB+display in bb_epaper
#ifdef BOARD_TRMNL_FRAME
    bbep.createVirtual(2560, 1440, BBEP_7COLOR); // create memory buffer to draw full EPD image into
    Log_info("Created virtual ePaper surface (2560x1440) for frame");
#else
    bbep.begin(dpList[pDevice->panel_set][0].OneBit);
#endif
  }
  if (strcmp(DEVICE_MODEL, "seeed_sticky_b") == 0 && bbep.testPanelType() == BBEP_CHIP_SSD16xx) {
    // New 3.97" panel needs a different ePaper configuration
    Log_info("Detected SSD1677 (old) Sticky panel type; switching profiles...");
    hw_config_init("seeed_sticky");
  } else {
    Log_info("Detected SSD2677 (new) Sticky panel type");
  }
#else // Parallel eink devices
#if defined(BOARD_SEEED_RETERMINAL_E1003)
  bbep.initIT8951(EPD_MOSI_PIN, EPD_MISO_PIN, EPD_SCK_PIN, EPD_CS_PIN, EPD_BUSY_PIN, EPD_RST_PIN, EPD_EN_PIN,
                  EPD_VCC_EN);
  bbep.setPanelSize(BBEP_DISPLAY_ED103TC2);
#else // normal parallel eink devices
#ifdef BOARD_TRMNL_X // the other FastEPD boards pin a FastEPD without enableClockFix
  // The clock fix washed out some X screens (FastEPD cee828c), so the server turns it on per device
  bbep.enableClockFix(bMissingClockFix); // must come before initPanel, which sets up the IO
#endif
  bbep.initPanel(pDevice->iBoardType);
#ifdef BOARD_TRMNL_X
  display_set_power_good_timeout_ms(0);
#endif
  if (pDevice->iPanelSize != BB_PANEL_NONE) {
    bbep.setPanelSize(pDevice->iPanelSize);
  }
#endif
#ifdef BOARD_TRMNL_X
//    bbep.initPanel(BB_PANEL_TRMNL_X);
  bbep.setPasses(3, 3); // The 10.3" panel needs fewer pushes
#endif
// #elif defined( BOARD_TRMNL_X_SENSORIAS3 )
//     bbep.initPanel(BB_PANEL_V7_RAW);
//     bbep.setPanelSize(1280, 720, BB_PANEL_FLAG_MIRROR_X, -1600);
// #elif defined( BOARD_TRMNL_X_SENSORIAC5 )
//     bbep.initPanel(BB_PANEL_SENSORIA_C5);
// #elif defined(BOARD_TRMNL_X_PAPERS3)
//     bbep.initPanel(BB_PANEL_M5PAPERS3);
// #elif defined(BOARD_TRMNL_X_LILYGO)
//     bbep.initPanel(BB_PANEL_EPDIY_V7);
//     bbep.setPanelSize(960, 540);
#endif // bb_epaper
  Log_info("dev module end");
}

/**
 * @brief Enable or disable light sleep at runtime
 * @param enabled true to enable light sleep, false to disable
 * @return none
 */
void display_set_light_sleep(uint8_t enabled) {
#ifdef BB_EPAPER
  bLightSleepWanted = enabled;
  display_apply_light_sleep(enabled);
#endif
}

// Clear any ghosting on the X display by wiping it black/white many times
void display_wipe(void) {
#ifdef BB_EPAPER

#ifdef BOARD_TRMNL_4CLR
  int refreshCount = 2;
#else
  int refreshCount = 60;
#endif

#ifndef BOARD_TRMNL_FRAME
  bbep.setPanelType(dpList[pDevice->panel_set][iTempProfile].OneBit);
  bbep.fillScreen(BBEP_WHITE);
  for (int i = 0; i < refreshCount; i++) {
    bbep.refresh(REFRESH_FULL); // 2 to 3 minutes of Black/White clearing of the display
  }
  bbep.sleep((bbep.capabilities() & BBEP_4COLOR) ? DEEP_SLEEP : LIGHT_SLEEP);
#endif // !BOARD_TRMNL_FRAME
#else
  int rc = BBEP_SUCCESS;
  bbep.setMode(BB_MODE_1BPP);
  bbep.fillScreen(BBEP_WHITE);
  for (int i = 0; i < 100 && rc == BBEP_SUCCESS; i++) { // 200 black/white cycles should remove any ghosting
    rc = bbep.fullUpdate(CLEAR_SLOW, true);
  }
  bbep.einkPower(0); // power off the display
  if (rc != BBEP_SUCCESS) {
    Log_error("FastEPD reported error %d; potentially a hardware fault", rc);
  }
#endif
} /* display_wipe() */

/**
 * @brief Function to sleep the ESP32 while saving power
 * @param u32Millis represents the sleep time in milliseconds
 * @return none
 */
void display_sleep(uint32_t u32Millis) {
#ifdef DO_NOT_LIGHT_SLEEP
  delay(u32Millis);
#else
    // Runtime control for light sleep (true = enabled, false = disabled)
  static bool light_sleep_enabled = true;
#ifdef BOARD_TRMNL_GEN2
  // Light sleep with the WiFi radio running hangs the ESP32-C5
  bool wifi_on = WiFi.getMode() != WIFI_MODE_NULL;
#else
  bool wifi_on = false;
#endif
  if (!light_sleep_enabled || wifi_on) {
    delay(u32Millis);
  } else {
    esp_sleep_enable_timer_wakeup(u32Millis * 1000L);
    esp_light_sleep_start();
  }
#endif
}

/**
 * @brief Function to reset the display
 * @param none
 * @return none
 */
void display_reset(void) {
  Log_info("e-Paper Clear start");
  bbep.fillScreen(BBEP_WHITE);
#ifdef BB_EPAPER
  display_set_light_sleep(true);
  if (!display_update_epaper(apiDisplayResult.response.maximum_compatibility ? REFRESH_FULL : REFRESH_FAST, true)) {
    Log_error("display_reset: e-paper update failed");
  }
#else
  int rc = bbep.fullUpdate();
  if (rc != BBEP_SUCCESS) {
    Log_error("FastEPD reported error %d; potentially a hardware fault", rc);
  }
#endif
  Log_info("e-Paper Clear end");
    // DEV_Delay_ms(500);
}

/**
 * @brief Function to read the display height
 * @return uint16_t - height of display in pixels
 */
uint16_t display_height() { return bbep.height(); }

/**
 * @brief Function to read the display width
 * @return uint16_t - width of display in pixels
 */
uint16_t display_width() { return bbep.width(); }

#if defined(BB_EPAPER) && !defined(BOARD_TRMNL_FRAME)
// A BMP can't be the framebuffer itself on a bigger panel (reTerminal E1004): bb_epaper would read past its end
static bool bmp_is_smaller_than_panel(const uint8_t *bmp) {
  const int width = bmp[18] | (bmp[19] << 8);
  const int height = bmp[22] | (bmp[23] << 8);
  return width <= bbep.width() && height <= bbep.height() && (width < bbep.width() || height < bbep.height());
}
#endif // BB_EPAPER && !BOARD_TRMNL_FRAME

// Draws a PNG, JPEG, Group5 or BMP image into the panel driver and picks the refresh mode it needs;
// false when there was no memory to draw it
static bool draw_image(uint8_t *image_buffer, int data_size, int *pRefreshMode, bool *pAlloc) {
  bool isPNG = data_size >= 4 && MOTOLONG(image_buffer) == (int32_t)0x89504e47;
  auto width = display_width();
  auto height = display_height();
  bool bAlloc = false;
#ifdef BB_EPAPER
  int iRefreshMode = REFRESH_FULL; // assume full (slow) refresh
#else
  int iRefreshMode = 0;
#endif

#ifdef BB_EPAPER
  display_select_one_bit_panel();
#endif // BB_EPAPER
  if (isPNG == true && data_size < MAX_IMAGE_SIZE) {
    Log_info("Drawing PNG");
    iRefreshMode = png_to_epd(image_buffer, data_size, false);
    if (iRefreshMode < 0) return false; // no decoder memory, no frame buffer, or PNGdec rejected the file
#ifdef BOARD_TRMNL_FRAME
    // png_to_epd() leaves its framebuffer for FrameUpdate(); refresh_epaper() frees it after the update so the
    // next image doesn't allocate a second one
    bAlloc = true;
#endif // BOARD_TRMNL_FRAME
  } else if (MOTOSHORT(image_buffer) == 0xffd8) {
    Log_info("Drawing JPEG");
    iRefreshMode = jpeg_to_epd(image_buffer, data_size);
    if (iRefreshMode < 0) return false; // no decoder memory, or the JPEG does not fit the panel
  } else // uncompressed BMP or Group5 compressed image
  {
    if (*(uint16_t *)image_buffer == BB_BITMAP_MARKER) {
      // G5 compressed image
      BB_BITMAP *pBBB = (BB_BITMAP *)image_buffer;
#ifdef BB_EPAPER
#ifndef BOARD_TRMNL_FRAME
      bbep.setMemoryMode(BBEP_MODE_1BPP); // use 1-bit mode to save memory
#endif // !BOARD_TRMNL_FRAME
      if (bbep.allocBuffer(false) != BBEP_SUCCESS) {
        Log_info("Error allocating bb_epaper frame buffer");
        return false;
      }
      bAlloc = true;
#endif
        //    int x = (width - pBBB->width)/2;
        //    int y = (height - pBBB->height)/2; // center it
        // place it in the lower right corner
      int x = (width - pBBB->width);
      int y = (height - pBBB->height);
      if (x > 0 || y > 0) // only clear if the image is smaller than the display
      {
        bbep.fillScreen(BBEP_WHITE);
      }
      bbep.loadG5Image(image_buffer, x, y, BBEP_WHITE, BBEP_BLACK);
#ifdef BOARD_TRMNL_X
      display_draw_battery_icon(bbep.width() - DISPLAY_BATTERY_ICON_W - DISPLAY_BATTERY_ICON_MARGIN,
                                DISPLAY_BATTERY_ICON_MARGIN);
#endif // BOARD_TRMNL_X
#if defined(BB_EPAPER) && !defined(BOARD_TRMNL_FRAME)
    } else if (bmp_is_smaller_than_panel(image_buffer)) {
      bbep.setMemoryMode(BBEP_MODE_1BPP); // use 1-bit mode to save memory
      if (bbep.allocBuffer(false) != BBEP_SUCCESS) {
        Log_error("Error allocating bb_epaper frame buffer");
        return false;
      }
      bAlloc = true;
      bbep.fillScreen(BBEP_WHITE);
      const bool bReversed = bmpIsPaletteReversed(image_buffer); // palette may be [white, black]
      bbep.loadBMP(image_buffer, 0, 0, bReversed ? BBEP_BLACK : BBEP_WHITE, bReversed ? BBEP_WHITE : BBEP_BLACK);
#endif // BB_EPAPER && !BOARD_TRMNL_FRAME
    } else {
         // This work-around is due to a lack of RAM; the correct method would be to use loadBMP()
      const int iBmpWidth = image_buffer[18] | (image_buffer[19] << 8);
      const int iBmpHeight = image_buffer[22] | (image_buffer[23] << 8);
      bmpNormalizePolarity(image_buffer, image_buffer + 62,
                           (iBmpWidth / 8) * iBmpHeight); // palette may be [white, black]
      flip_image(image_buffer + 62, iBmpWidth, iBmpHeight, false); // fix bottom-up bitmap images
#ifdef BB_EPAPER
      bbep.setMemoryMode(BBEP_MODE_1BPP);
      bbep.setBuffer(image_buffer + 62); // uncompressed 1-bpp bitmap
#endif // BB_EPAPER
    }
#ifdef BB_EPAPER
    iRefreshMode = REFRESH_PARTIAL;
    if (bbep.capabilities() & (BBEP_3COLOR | BBEP_4COLOR | BBEP_7COLOR)) {
      iRefreshMode = REFRESH_FAST; // try fast refresh for B/W content
    }
    bbep.writePlane(PLANE_0, false, iRefreshMode); // send image data to the EPD (converting it if needed to 4/6-clr)
#endif // BB_EPAPER
    iUpdateCount = 1; // use partial update
  }
  *pRefreshMode = iRefreshMode;
  *pAlloc = bAlloc;
  return true;
}

// Saves the temperature profile the server asked for, when it changed
static void save_temp_profile_from_api(void) {
  // Cached/menu redraws can happen before this wake has fetched a display response.
  if (!apiDisplayResult.received) return;
  if (iTempProfile != apiDisplayResult.response.temp_profile) {
    iTempProfile = apiDisplayResult.response.temp_profile;
    Log_info("Saving new temperature profile (%" PRIu32 ") to FLASH", iTempProfile);
    preferences.putUInt(PREFERENCES_TEMP_PROFILE, iTempProfile);
  }
}

// Saves the missing clock fix setting the server asked for, when it changed; display_init uses it next wake
static void save_missing_clock_fix_from_api(void) {
  if (!apiDisplayResult.received) return;
  if (bMissingClockFix != apiDisplayResult.response.missing_clock_fix) {
    bMissingClockFix = apiDisplayResult.response.missing_clock_fix;
    Log_info("Saving missing clock fix (%s) to FLASH", bMissingClockFix ? "on" : "off");
    preferences.putBool(PREFERENCES_MISSING_CLOCK_FIX, bMissingClockFix);
  }
}

bool display_full_refresh_due(void) { return (iUpdateCount & 7) == 0; }

#ifdef BB_EPAPER
// Adjusts the image's refresh mode for the refresh count, the server's settings and the panel
static int choose_refresh_mode(int iRefreshMode, bool *pWait) {
  bool bWait = *pWait;
  if (display_full_refresh_due() || apiDisplayResult.response.maximum_compatibility == true) {
    Log_info("%s [%d]: Forcing full refresh; desired refresh mode was: %d\r\n", __FILE__, __LINE__, iRefreshMode);
    iRefreshMode = REFRESH_FULL;
  }
  int refresh_seconds = refreshInterval.seconds();
  if (refresh_seconds >= 30 * 60 && iRefreshMode == REFRESH_PARTIAL) {
        // For users who set updates 30 minutes or longer, use the "fast" update to prevent ghosting
    Log_info("%s [%d]: Forcing fast refresh (not partial) since the TRMNL refresh_rate is set to > 30 min\n", __FILE__,
             __LINE__);
    iRefreshMode = REFRESH_FAST;
  }
  if (bbep.capabilities() & (BBEP_4GRAY | BBEP_4COLOR | BBEP_3COLOR | BBEP_7COLOR)) bWait = 1;
  if (!bWait) {
    iRefreshMode = REFRESH_FAST; // fast update when showing loading screen
  }
  Log_info("%s [%d]: EPD refresh mode: %d\r\n", __FILE__, __LINE__, iRefreshMode);
  *pWait = bWait;
  return iRefreshMode;
}

// Refreshes the panel with the drawn image; false when the update failed
static bool refresh_epaper(int iRefreshMode, bool bWait, bool bAlloc) {
  static int i426Workaround = 0;
#ifdef DO_NOT_LIGHT_SLEEP
  display_set_light_sleep(false);
#else
  display_set_light_sleep(true);
#endif // DO_NOT_LIGHT_SLEEP
  if (bbep.getPanelType() == EP397_800x480 && iRefreshMode == REFRESH_FAST) {
        // Seeed Sticky: fast refresh on this panel isn't working and full refresh = fast
    iRefreshMode = REFRESH_FULL;
  }
  bool bWritePlane = bAlloc;
#ifdef BOARD_TRMNL_FRAME
  bWritePlane &= (iRefreshMode != REFRESH_FULL);
#endif // BOARD_TRMNL_FRAME
  if (!display_update_epaper(iRefreshMode, bWait, bWritePlane)) {
    Log_error("display_show_image: e-paper update failed");
    if (bAlloc) {
      bbep.freeBuffer();
    }
    return false;
  }

  if ((bbep.getPanelType() == EP426_800x480 || bbep.getPanelType() == EP426_800x480_4GRAY ||
       bbep.getPanelType() == EP397_800x480 ||
       bbep.getPanelType() == EP397_800x480_4GRAY) /* && iRefreshMode == REFRESH_PARTIAL*/) {
    i426Workaround = 1; // need to re-initialize the controller for another update before sleeping
  }
  if (bAlloc) {
    bbep.freeBuffer();
  }
  return true;
}

static void write_frame(uint8_t command, const uint8_t *frame) {
  bbep.writeCmd(command);
  bbep.writeData((uint8_t *)frame, (bbep.width() + 7) / 8 * bbep.height());
}

// bb_epaper's wait sleeps 11 ms before it looks at BUSY and then checks only every 20 ms
static void wait_until_idle(void) {
  const uint32_t started = millis();
  delayMicroseconds(100); // BUSY goes low a few microseconds after the command
  while (digitalRead(bbep._bbep.iBUSYPin) == LOW && millis() - started < 5000)
    delay(1);
}

// Each table: level select (2 bits a phase: 00 GND, 01 VDH = black, 10 VDL = white), four phase lengths in frames and a
// repeat count; changing pixels go straight to the target and unchanged ones get no voltage.
static void send_live_partial_lut(void) {
  const uint8_t drive = 15, rest = 1; // at 50 Hz: 0.3 s
  const struct {
    uint8_t command, length, changeLevels;
  } tables[] = {
      {UC8151_LUT_VCOM, 44, 0x00}, // VCOM stays at its DC level
      {UC8151_LUT_WW, 42, 0x00}, // unchanged white
      {UC8151_LUT_BW, 42, 0x48}, // black to white
      {UC8151_LUT_WB, 42, 0x84}, // white to black
      {UC8151_LUT_BB, 42, 0x00}, // unchanged black
      {UC8151_LUT_VCOM2, 42, 0x00}, // the border
  };
  uint8_t lut[44];
  for (const auto &table : tables) {
    memset(lut, 0, sizeof(lut));
    const uint8_t groups[6] = {table.changeLevels, 0, 0, drive, rest, 0x01};
    memcpy(lut, groups, sizeof(groups));
    bbep.writeCmd(table.command);
    bbep.writeData(lut, table.length);
  }
}

static void send_live_partial_settings(void) {
  const uint8_t pll = 0x06; // 50 Hz, the panel's own
  const uint8_t tcon = 0x22; // the panel's own gate/source non-overlap
  const uint8_t vdcs = 0x1E; // VCOM -1.6 V, the OG panel's factory value; the -0.1 V default fades black
  const uint8_t pwr[5] = {0x07, 0x07, 0x3f, 0x3f, 0x03}, psr = 0x3f, cdi[2] = {0x39, 0x07};
  bbep.writeCmd(0x30);
  bbep.writeData((uint8_t *)&pll, 1);
  bbep.writeCmd(UC8151_PWR);
  bbep.writeData((uint8_t *)pwr, sizeof(pwr));
  bbep.writeCmd(UC8151_PSR); // waveform from the registers, not the panel's OTP
  bbep.writeData((uint8_t *)&psr, 1);
  bbep.writeCmd(UC8151_CDI); // the border from its own table
  bbep.writeData((uint8_t *)cdi, sizeof(cdi));
  bbep.writeCmd(UC8151_TCON);
  bbep.writeData((uint8_t *)&tcon, 1);
  send_live_partial_lut();
  bbep.writeCmd(0x82);
  bbep.writeData((uint8_t *)&vdcs, 1);
}

bool display_live_supported(void) {
  display_select_one_bit_panel(true); // after a gray image the panel is set up for 2 bits
  const int panel = bbep.getPanelType();
  return bbep.getChip() == BBEP_CHIP_UC81xx && (panel == EP75_800x480 || panel == EP75_800x480_GEN2);
}

static void power_off(void) {
  // unknown whether the UC8179 holds a DC level across the ink while powered and idle, so never leave it on
  wait_until_idle();
  bbep.writeCmd(UC8151_POFF);
  wait_until_idle();
}

// Starts the panel's power-on, which takes 130 ms, so the frame can be decoded and sent meanwhile
bool display_live_begin(const uint8_t *on_screen_frame) {
  if (!display_live_supported()) return false;
  const bool lastDrawWasLive = iPanelDraws == drawsAfterLiveFrame;
  const int x1 = bbep.width() - 1, y1 = bbep.height() - 1;
  const uint8_t ptl[9] = {0, 0, (uint8_t)(x1 >> 8), (uint8_t)(x1 | 7), 0, 0, (uint8_t)(y1 >> 8), (uint8_t)y1, 0x00};
  bbep.writeCmd(UC8151_PTIN);
  bbep.writeCmd(UC8151_PTL);
  bbep.writeData((uint8_t *)ptl, sizeof(ptl));
  if (!lastDrawWasLive) {
    write_frame(UC8151_DTM1, on_screen_frame);
    send_live_partial_settings();
  }
  bbep.writeCmd(UC8151_PON);
  return true;
}

bool display_show_frame(uint8_t *frame) {
  display_select_one_bit_panel();
  bbep.setPanelType(dpList[pDevice->panel_set][iTempProfile].OneBit);
  bbep.setMemoryMode(BBEP_MODE_1BPP);
  bbep.setBuffer(frame);
  bbep.writePlane(bbep.getPanelType() == EP75_800x480 ? PLANE_0 : PLANE_FALSE_DIFF);
  bbep.setBuffer(nullptr); // the frame belongs to the caller, which may free it
  bool bWait = true;
  const int iRefreshMode = choose_refresh_mode(REFRESH_PARTIAL, &bWait);
  save_temp_profile_from_api();
  if (!refresh_epaper(iRefreshMode, bWait, false)) return false;
  iUpdateCount++;
  return true;
}

void display_live_cancel(void) {
  power_off();
  bbep.writeCmd(UC8151_PTOU);
}

void display_live_finish(const uint8_t *frame) {
  write_frame(UC8151_DTM2, frame);
  wait_until_idle(); // the power-on
  bbep.writeCmd(UC8151_DRF);
  power_off();
  bbep.writeCmd(UC8151_PTOU);
  bCanDoPartial = true;
  iUpdateCount++;
  iPanelDraws++;
  drawsAfterLiveFrame = iPanelDraws;
}
#else
// Pushes the drawn image to the panel with the right clearing passes
// Power good came after 33 ms on our desk TRMNL X
static const uint32_t SLOW_POWER_ON_MS = 200;

static void refresh_fastepd(bool bSkipClear) {
  {
    int rc = bbep.setCustomMatrix(u8_graytable, sizeof(u8_graytable));
    Log_info("%s [%d]: setCustomMatrix returned %d\r\n", __FILE__, __LINE__, rc);

 //   if (bbep.getPreviousMode() != BB_MODE_NONE && (bbep.getMode() == BB_MODE_1BPP || bbep.getMode() ==
 //   BB_MODE_2BPP)) {
    //       Log_info("%s [%d]: Using partial update since we have a copy of the previous image\n", __FILE__, __LINE__);
    //       bbep.setPasses(6,6);
    //       bbep.partialUpdate(false); // we have a previous image to diff against; use a non-flickering update
    //   } else {
    // bWait=false means loading screen: skip clearing passes so it appears
    // faster. Ghosting from the previous image is acceptable since the
    // real content refresh (bWait=true) immediately follows.
    int iClearMode = bSkipClear                                           ? CLEAR_NONE
                     : (display_full_refresh_due() || (iTempProfile > 0)) ? CLEAR_SLOW
                                                                          : CLEAR_FAST;
    Log_info("fullUpdate clear mode = %d\n", iClearMode);
    uint32_t power_on_start_ms = millis();
    rc = bbep.einkPower(1);
    uint32_t power_on_ms = millis() - power_on_start_ms;
    last_panel_power_on_ms = power_on_ms;
    if (rc != BBEP_SUCCESS || power_on_ms > SLOW_POWER_ON_MS) {
      Log_error("einkPower rc %d in %" PRIu32 " ms", rc, power_on_ms); // error level, so it is uploaded
    }
    if (rc == BBEP_SUCCESS) rc = bbep.fullUpdate(iClearMode, false);
    if (rc != BBEP_SUCCESS) {
      DisplayedImage::fail(); // redraw on the next wake
      Log_error("FastEPD reported error %d; potentially a hardware fault", rc);
    }
    //   }
  }
}
#endif // BB_EPAPER

/**
 * @brief Function to show the image on the display
 * @param image_buffer pointer to the uint8_t image buffer
 * @return false when it could not draw
 */
bool display_show_image(uint8_t *image_buffer, int data_size, bool bWait, bool bSkipClear) {
  int iRefreshMode;
  bool bAlloc;

  Log_info("display_show_image start");
  Log_info("maximum_compatibility = %d\n", apiDisplayResult.response.maximum_compatibility);
  if (!draw_image(image_buffer, data_size, &iRefreshMode, &bAlloc)) {
    return false;
  }
  Log_info("Display refresh start");
  save_temp_profile_from_api();
  save_missing_clock_fix_from_api();
#ifdef BB_EPAPER
#ifndef BOARD_TRMNL_FRAME
  iRefreshMode = choose_refresh_mode(iRefreshMode, &bWait);
#endif // !BOARD_TRMNL_FRAME
  if (!refresh_epaper(iRefreshMode, bWait, bAlloc)) {
    return false;
  }
#else
#ifdef BOARD_TRMNL_X // the other FastEPD boards pin a FastEPD without setPowerTimeout
  display_set_power_good_timeout_ms(apiDisplayResult.received ? apiDisplayResult.response.power_good_timeout : 0);
#endif
  refresh_fastepd(bSkipClear);
#endif
  iUpdateCount++;
  Log_info("display_show_image end");
  return true;
}
/**
 * @brief Function to got the display to the sleep
 * @param none
 * @return none
 */
void display_sleep(void) {
  Log_info("Goto Sleep...");
#ifdef BB_EPAPER
  bbep.sleep((bbep.capabilities() & BBEP_4COLOR) ? DEEP_SLEEP : LIGHT_SLEEP);
  drawsAfterLiveFrame = UINT32_MAX; // waking it resets the controller
#else
  bbep.einkPower(0);
  bbep.deInit();
#endif
}
