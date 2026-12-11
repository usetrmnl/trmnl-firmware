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

#ifdef TRMNL_FASTEPD_PARTIAL
#include <esp_rom_crc.h>
#include <esp_system.h>
#include <filesystem.h>
#include <partial_refresh.h>
#endif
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

bool display_update_epaper(int refreshMode, bool wait, bool writePlane, uint8_t plane) {
#if defined(BOARD_SEEED_RETERMINAL_E1002) || defined(BOARD_SEEED_RETERMINAL_E1004) || defined(BOARD_TRMNL_GEN2)
    // Light sleep with the WiFi radio running is unsupported
  if (bLightSleepWanted && WiFi.getMode() != WIFI_MODE_NULL) {
    display_apply_light_sleep(false);
  } else {
    display_apply_light_sleep(bLightSleepWanted);
  }
#endif
#ifdef BOARD_TRMNL_FRAME
  FrameUpdate((uint8_t *)bbep.getBuffer(), (writePlane) ? REFRESH_FAST : REFRESH_FULL);
#else
  if (writePlane) {
    bbep.writePlane(plane);
  }
  if (bbep.capabilities() & (BBEP_3COLOR | BBEP_4COLOR | BBEP_7COLOR)) {
    Log_info("Color EPD, must use full refresh mode");
    refreshMode = REFRESH_FULL;
    if (bbep.capabilities() & BBEP_7COLOR) {
      wait = true;
    }
  } else if (refreshMode == REFRESH_PARTIAL && !bCanDoPartial) {
    refreshMode = REFRESH_FAST;
    Log_info("Can't do partial refresh, no previous image");
  } else if (refreshMode == REFRESH_PARTIAL) {
    Log_info("Have valid previous image in EPD memory, doing partial refresh");
  }
  bbep.refresh(refreshMode, wait);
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
  DisplayedImage::cover();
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
  DisplayedImage::cover();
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

// Draws a PNG, JPEG, Group5 or BMP image into the panel driver and picks the refresh mode it needs;
// distinguish malformed input from allocation failure so only bad cache entries are evicted
static ImageDrawResult draw_image(uint8_t *image_buffer, int data_size, int *pRefreshMode, bool *pAlloc) {
  if (!image_buffer || data_size < 4) return ImageDrawResult::InvalidImage;
  bool isPNG = MOTOLONG(image_buffer) == (int32_t)0x89504e47;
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
  if (isPNG) {
    if (data_size > MAX_IMAGE_SIZE || data_size < 33) return ImageDrawResult::InvalidImage;
    Log_info("Drawing PNG");
    iRefreshMode = png_to_epd(image_buffer, data_size, false);
    if (iRefreshMode < 0) return decodeFailure(iRefreshMode);
#ifdef BOARD_TRMNL_FRAME
    // png_to_epd() leaves its framebuffer for FrameUpdate(); refresh_epaper() frees it after the update so the
    // next image doesn't allocate a second one
    bAlloc = true;
#endif // BOARD_TRMNL_FRAME
  } else if (MOTOSHORT(image_buffer) == 0xffd8) {
    Log_info("Drawing JPEG");
    iRefreshMode = jpeg_to_epd(image_buffer, data_size);
    if (iRefreshMode < 0) return decodeFailure(iRefreshMode);
  } else // uncompressed BMP or Group5 compressed image
  {
    if (*(uint16_t *)image_buffer == BB_BITMAP_MARKER) {
      if (data_size < 8) return ImageDrawResult::InvalidImage;
      // G5 compressed image
      BB_BITMAP *pBBB = (BB_BITMAP *)image_buffer;
#ifdef BB_EPAPER
#ifndef BOARD_TRMNL_FRAME
      bbep.setMemoryMode(BBEP_MODE_1BPP); // use 1-bit mode to save memory
#endif // !BOARD_TRMNL_FRAME
      if (bbep.allocBuffer(false) != BBEP_SUCCESS) {
        Log_info("Error allocating bb_epaper frame buffer");
        return ImageDrawResult::NoMemory;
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
    } else {
         // This work-around is due to a lack of RAM; the correct method would be to use loadBMP()
      if (data_size < 62 || image_buffer[0] != 'B' || image_buffer[1] != 'M') return ImageDrawResult::InvalidImage;
      const int iBmpWidth = image_buffer[18] | (image_buffer[19] << 8);
      const int iBmpHeight = image_buffer[22] | (image_buffer[23] << 8);
      if (iBmpWidth == 0 || iBmpHeight == 0 || (iBmpWidth / 8) * iBmpHeight > data_size - 62)
        return ImageDrawResult::InvalidImage;
      bmpNormalizePolarity(image_buffer, image_buffer + 62,
                           (iBmpWidth / 8) * iBmpHeight); // palette may be [white, black]
      flip_image(image_buffer + 62, iBmpWidth, iBmpHeight, false); // fix bottom-up bitmap images
#ifdef BB_EPAPER
      bbep.setMemoryMode(BBEP_MODE_1BPP);
      bbep.setBuffer(image_buffer + 62); // uncompressed 1-bpp bitmap
#endif // BB_EPAPER
    }
#ifdef BB_EPAPER
    bbep.writePlane(); // send image data to the EPD (converting it if needed to 4/6-clr)
    iRefreshMode = REFRESH_PARTIAL;
#endif // BB_EPAPER
    iUpdateCount = 1; // use partial update
  }
  *pRefreshMode = iRefreshMode;
  *pAlloc = bAlloc;
  return ImageDrawResult::Shown;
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

#ifdef BB_EPAPER
// Adjusts the image's refresh mode for the refresh count, the server's settings and the panel
static int choose_refresh_mode(int iRefreshMode, bool *pWait) {
  bool bWait = *pWait;
  if ((iUpdateCount & 7) == 0 || apiDisplayResult.response.maximum_compatibility == true) {
    Log_info("%s [%d]: Forcing full refresh; desired refresh mode was: %d\r\n", __FILE__, __LINE__, iRefreshMode);
    iRefreshMode = REFRESH_FULL; // force full refresh every 8 partials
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
  if (!display_update_epaper(iRefreshMode, bWait, bAlloc)) {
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
#else
// Pushes the drawn image to the panel with the right clearing passes
// Power good came after 33 ms on our desk TRMNL X
static const uint32_t SLOW_POWER_ON_MS = 200;

#ifdef TRMNL_FASTEPD_PARTIAL
static RTC_DATA_ATTR PartialRefresh::History history = {};

static bool profile_unchanged() {
  return apiDisplayResult.received && apiDisplayResult.response.temp_profile == iTempProfile &&
         apiDisplayResult.response.missing_clock_fix == bMissingClockFix && bbep.getRotation() == 0;
}

#ifdef TRMNL_VERIFIED_PARTIAL_REFRESH
// A successful full draw can be skipped on the next identical request, even for grayscale.
// Only a verified monochrome draw can seed a differential update.
bool display_can_skip_verified() {
  return wakeup_reason == ESP_SLEEP_WAKEUP_TIMER && esp_reset_reason() == ESP_RST_DEEPSLEEP &&
         !stay_awake_for_touchbar && special_function == SF_NONE && profile_unchanged();
}
#endif

// The e-paper survives deep sleep, the FastEPD buffers do not. Never use a buffer seeded by
// a menu or touch indicator as the previous playlist image.
static PartialRefresh::Action compare_visible_frame() {
  using namespace PartialRefresh;
#ifdef TRMNL_VERIFIED_PARTIAL_REFRESH
  if (!display_can_skip_verified() || !history.valid || !DisplayedImage::exists() ||
      !image_hash::isPath(DisplayedImage::get()))
    return Action::Clean;
#else
  if (!history.canRestore(DisplayedImage::exists(), wakeup_reason == ESP_SLEEP_WAKEUP_TIMER,
                          stay_awake_for_touchbar || special_function != SF_NONE))
    return Action::Full;
#endif

  uint8_t *old = nullptr;
  const size_t len = filesystem_read_and_allocate(DisplayedImage::get(), &old);
  bool restored = false;
  if (old && len <= MAX_IMAGE_SIZE && nativeMono(old, len, bbep.width(), bbep.height()) &&
      esp_rom_crc32_le(0, old, len) == history.checksum) {
    bbep.setPreviousMode(BB_MODE_NONE);
    restored =
      png_to_epd(old, len, true) >= 0 && bbep.getPreviousMode() == BB_MODE_1BPP && bbep.getMode() == BB_MODE_1BPP;
  }
  free(old);
  if (!restored) {
    bbep.setPreviousMode(BB_MODE_NONE);
#ifdef TRMNL_VERIFIED_PARTIAL_REFRESH
    Log_info("FastEPD: previous PNG unavailable or invalid, cleaning panel");
    return Action::Clean;
#else
    return Action::Full;
#endif
  }
  const size_t bytes = size_t(bbep.width() / 8) * bbep.height();
#ifdef TRMNL_VERIFIED_PARTIAL_REFRESH
  const Decision decision = compareVerified(bbep.previousBuffer(), bbep.currentBuffer(), bytes, history.partials);
  Log_info("FastEPD: %u/%u pixels changed, %u erased, %u prior partials", unsigned(decision.changed),
           unsigned(bytes * 8), unsigned(decision.erased), unsigned(history.partials));
  return decision.action;
#else
  return compare(bbep.previousBuffer(), bbep.currentBuffer(), bytes, history.partials);
#endif
}
#endif

static bool refresh_fastepd(bool bSkipClear, bool partial, bool clean) {
  if (bbep.getMode() == BB_MODE_4BPP) {
    int rc = bbep.setCustomMatrix(u8_graytable, sizeof(u8_graytable));
    if (rc != BBEP_SUCCESS) {
      Log_error("FastEPD grayscale setup failed: %d", rc);
      return false;
    }
  }
  uint32_t power_on_start_ms = millis();
  int rc = bbep.einkPower(1);
  uint32_t power_on_ms = millis() - power_on_start_ms;
  last_panel_power_on_ms = power_on_ms;
  if (rc != BBEP_SUCCESS || power_on_ms > SLOW_POWER_ON_MS) {
    Log_error("einkPower rc %d in %" PRIu32 " ms", rc, power_on_ms);
  }
  if (rc == BBEP_SUCCESS) {
    if (partial) {
      Log_info("FastEPD partial update");
      rc = bbep.partialUpdate(false);
    } else {
      // Only the short-lived loading screen may omit the clearing passes.
      const bool slow = clean || (iUpdateCount & 7) == 0 || iTempProfile > 0;
      const int clearMode = bSkipClear ? CLEAR_NONE : (slow ? CLEAR_SLOW : CLEAR_FAST);
      Log_info("fullUpdate clear mode = %d\n", clearMode);
      rc = bbep.fullUpdate(clearMode, false);
    }
  }
  if (rc != BBEP_SUCCESS) {
    bbep.einkPower(0);
    Log_error("FastEPD reported error %d; potentially a hardware fault", rc);
  }
  return rc == BBEP_SUCCESS;
}
#endif // BB_EPAPER

/**
 * @brief Function to show the image on the display
 * @param image_buffer pointer to the uint8_t image buffer
 * @return Shown only after the driver accepts the complete frame
 */
ImageDrawResult display_show_image(uint8_t *image_buffer, int data_size, bool bWait, bool bSkipClear,
                                   bool playlistFrame) {
  int iRefreshMode;
  bool bAlloc;

  Log_info("display_show_image start");
  Log_info("maximum_compatibility = %d\n", apiDisplayResult.response.maximum_compatibility);
#ifdef TRMNL_FASTEPD_PARTIAL
  if (!bbep.currentBuffer() || !bbep.previousBuffer() || !bbep.tempBuffer()) return ImageDrawResult::NoMemory;
#endif
  const auto decoded = draw_image(image_buffer, data_size, &iRefreshMode, &bAlloc);
  if (decoded != ImageDrawResult::Shown) return decoded;
#ifdef TRMNL_FASTEPD_PARTIAL
  using PartialRefresh::Action;
  // Reject both sides of a panel profile change, and require a native, unrotated 1-bit frame.
  const bool track = playlistFrame && bWait && !bSkipClear && profile_unchanged() &&
                     !apiDisplayResult.response.maximum_compatibility && iTempProfile == TEMP_PROFILE_DEFAULT &&
                     PartialRefresh::supportsGeometry(bbep.width(), bbep.height()) && bbep.getMode() == BB_MODE_1BPP &&
                     PartialRefresh::nativeMono(image_buffer, data_size, bbep.width(), bbep.height());
#ifdef TRMNL_VERIFIED_PARTIAL_REFRESH
  const Action fallback = playlistFrame ? Action::Clean : Action::Full;
#else
  const Action fallback = Action::Full;
#endif
  const Action action = track ? compare_visible_frame() : fallback;
  // FastEPD mutates the previous buffer before the panel confirms success.
  history.valid = false;
#endif
  // Once the driver starts driving pixels, the old image is no longer a safe match.
  DisplayedImage::cover();
  Log_info("Display refresh start");
  save_temp_profile_from_api();
  save_missing_clock_fix_from_api();
#ifdef BB_EPAPER
#ifndef BOARD_TRMNL_FRAME
  iRefreshMode = choose_refresh_mode(iRefreshMode, &bWait);
#endif // !BOARD_TRMNL_FRAME
  if (!refresh_epaper(iRefreshMode, bWait, bAlloc)) return ImageDrawResult::PanelFailed;
#else
#ifdef BOARD_TRMNL_X // the other FastEPD boards pin a FastEPD without setPowerTimeout
  display_set_power_good_timeout_ms(apiDisplayResult.received ? apiDisplayResult.response.power_good_timeout : 0);
#endif
#ifdef TRMNL_FASTEPD_PARTIAL
  if (action != Action::Skip && !refresh_fastepd(bSkipClear, action == Action::Partial, action == Action::Clean))
    return ImageDrawResult::PanelFailed;
  if (track) history.commit(action, esp_rom_crc32_le(0, image_buffer, data_size));
  if (action == Action::Skip) {
    Log_info("Identical monochrome pixels, skipped panel update");
    return ImageDrawResult::Shown;
  }
#else
  if (!refresh_fastepd(bSkipClear, false, false)) return ImageDrawResult::PanelFailed;
#endif
#endif
  iUpdateCount++;
  Log_info("display_show_image end");
  return ImageDrawResult::Shown;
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
#else
  bbep.einkPower(0);
  bbep.deInit();
#endif
}
