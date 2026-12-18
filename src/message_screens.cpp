#include <board_config.h>
#include <display_internal.h>
#include <display_widgets.h>
#include <globals.h>
#include <initializer_list>
#include <message_screens.h>
#include <trmnl_log.h>

#include "Group5.h"
#include "displayed_image.h"
#include "fonts.h"
#include "messages.h"
#include "wifi_connect_qr.h"
#include "wifi_failed_qr.h"

// Prints text centered across the screen at row y (-1 = the current row), then moves to the next row.
// A template so it calls the same getStringBox()/println() overload the text's type always did.
template <typename T> static void draw_centered_line(const T &text, int y) {
  BB_RECT rect;
  bbep.getStringBox(text, &rect);
  bbep.setCursor((bbep.width() - rect.w) / 2, y);
  bbep.println(text);
}

static void draw_otg_turned_on_message(void) {
  const char string1[] = "OTG turned on!";
  draw_centered_line(string1, 430);
}

static void draw_otg_turned_off_message(void) {
  const char string1[] = "OTG turned off!";
  draw_centered_line(string1, 430);
}

static void draw_modem_flashing_message(void) {
  const char string1[] = "Flashing modem firmware...";
  draw_centered_line(string1, 430);
}

static void draw_modem_flash_failed_message(const char *message_text) {
  const char string1[] = "Failed to flash modem firmware.";
  draw_centered_line(string1, 430);

  const char string2[] = "The device will only support 2.4 GHz Wi-Fi.";
  draw_centered_line(string2, 500);
  if (message_text) {
    draw_centered_line(message_text, 570);
  }
}

static void draw_ready_to_ship_message(void) {
  const char string1[] = "Device is ready to ship!";
  draw_centered_line(string1, 430);

  const char string2[] = "Unplug the USB-C cable to finish shutting down.";
  draw_centered_line(string2, 500);
}

static void draw_shipping_mode_message(void) {
  const char string1[] = "Welcome to TRMNL.";
  draw_centered_line(string1, 430);

  const char string2[] = "Attach the dock and a USB-C cable to get started.";
  draw_centered_line(string2, 500);
}

static void draw_wifi_connect_message(void) {
  const char string1[] = "Connect to TRMNL Wi-Fi";
  draw_centered_line(string1, 430);
  const char string2[] = "on your phone or computer";
  draw_centered_line(string2, -1);
}

static void draw_wifi_failed_message(void) {
  BB_RECT rect;

  String string0 = "TRMNL firmware ";
  string0 += Messages::firmware_version();
#ifdef __BB_EPAPER__
  bbep.setCursor(40, 48); // place in upper left corner
#else
  bbep.setCursor(80, 104); // place in upper left corner
#endif
  bbep.println(string0);
  const char string1[] = "Can't connect to Wi-Fi. Will keep trying.";
  bbep.getStringBox(string1, &rect);
  bbep.setCursor((bbep.width() - rect.w) / 2, bbep.height() - (rect.h * 2) - 140);
  bbep.println(string1);
#ifndef BOARD_TRMNL_X
  const char string2[] = "Hold the button on the back to reset Wi-Fi, or scan the QR code for help.";
#else
  const char string2[] =
    "Tap the middle of the touch bar for Settings > Wi-Fi & Settings, or scan the QR code for help.";
#endif
  draw_centered_line(string2, -1);
#ifdef __BB_EPAPER__
  bbep.loadG5Image(wifi_failed_qr, bbep.width() - 66 - 40, 40, BBEP_WHITE, BBEP_BLACK);
#else // bigger for X
  bbep.loadG5Image(wifi_failed_qr, bbep.width() - (66 * 2) - 80, 80, BBEP_WHITE, BBEP_BLACK, 2.0f);
#endif
}

static void draw_wifi_internal_error_message(void) {
  BB_RECT rect;

  const char string1[] = "Wi-Fi connected, but";
#ifdef __BB_EPAPER__
  int x = 132;
#else
  int x = 0;
#endif
  bbep.getStringBox(string1, &rect);
#ifdef __BB_EPAPER__
  bbep.setCursor((bbep.width() - 132 - rect.w) / 2, 340);
#else
  bbep.setCursor((bbep.width() - rect.w) / 2, bbep.height() - (rect.h * 2) - 140);
#endif
  bbep.println(string1);
  const char string2[] = "can't connect to the API.";
  bbep.getStringBox(string2, &rect);
  bbep.setCursor((bbep.width() - x - rect.w) / 2, -1);
  bbep.println(string2);
  const char string3[] = "Try refreshing, or scan";
  bbep.getStringBox(string3, &rect);
  bbep.setCursor((bbep.width() - x - rect.w) / 2, -1);
  bbep.println(string3);
  const char string4[] = "the QR code for help.";
  bbep.getStringBox(string4, &rect);
  bbep.setCursor((bbep.width() - x - rect.w) / 2, -1);
  bbep.print(string4);
#ifdef __BB_EPAPER__
  bbep.loadG5Image(wifi_failed_qr, 639, 336, BBEP_WHITE, BBEP_BLACK);
#else // bigger for X
  bbep.loadG5Image(wifi_failed_qr, bbep.width() - (66 * 2) - 80, 80, BBEP_WHITE, BBEP_BLACK, 2.0f);
#endif
}

static void draw_wifi_weak_message(void) {
  BB_RECT rect;

  const char string1[] = "Wi-Fi connected, but the signal is weak.";
  bbep.getStringBox(string1, &rect);
#ifdef __BB_EPAPER__
  bbep.setCursor((bbep.width() - rect.w) / 2, 400);
#else
  bbep.setCursor((bbep.width() - rect.w) / 2, bbep.height() - 140 - rect.h);
#endif
  bbep.print(string1);
}

static void draw_image_download_failed_message(void) {
  const char string1[] = "API responded, but the image download failed.";
  draw_centered_line(string1, 340);
#ifndef BOARD_TRMNL_X
  const char string2[] = "Press the button on the back";
  const char string3[] = "to advance to the next screen.";
#else
  const char string2[] = "Tap the middle of the touch bar";
  const char string3[] = "and choose Next Screen to advance.";
#endif
  draw_centered_line(string2, -1);
  draw_centered_line(string3, -1);
}

static void draw_api_unable_to_connect_message(void) {
  const char string1[] = "Wi-Fi connected, but can't reach the API.";
  draw_centered_line(string1, 340);
#ifndef BOARD_TRMNL_X
  const char string2[] = "Press the button on the back to retry,";
#else
  const char string2[] = "Tap the right side of the touch bar to try again,";
#endif
  draw_centered_line(string2, -1);
  const char string3[] = "or check your internet connection.";
  draw_centered_line(string3, -1);
}

static void draw_api_setup_failed_message(void) {
  BB_RECT rect;

  const char string1[] = "Wi-Fi connected, but /api/setup returned an error.";
  bbep.getStringBox(string1, &rect);
#ifdef __BB_EPAPER__
  bbep.setCursor((bbep.width() - rect.w) / 2, 340);
#else
  bbep.setCursor((bbep.width() - rect.w) / 2, bbep.height() - 140 - (rect.h * 3));
#endif
  bbep.println(string1);
#ifndef BOARD_TRMNL_X
  const char string2[] = "Press the button on the back to retry,";
#else
  const char string2[] = "Tap the right side of the touch bar to try again,";
#endif
  draw_centered_line(string2, -1);
  const char string3[] = "or check your internet connection.";
  draw_centered_line(string3, -1);
}

static void draw_api_size_error_message(void) {
  BB_RECT rect;

  const char string1[] = "Wi-Fi connected, but TRMNL content is malformed.";
  bbep.getStringBox(string1, &rect);
#ifdef __BB_EPAPER__
  bbep.setCursor((bbep.width() - rect.w) / 2, 400);
#else
  bbep.setCursor((bbep.width() - rect.w) / 2, bbep.height() - 140 - (rect.h * 2));
#endif
  bbep.println(string1);
#ifndef BOARD_TRMNL_X
  const char string2[] = "Wait, or hold the button on the back to reset.";
#else
  const char string2[] = "Wait, or tap the middle of the touch bar for Settings > Wi-Fi & Settings.";
#endif
  draw_centered_line(string2, -1);
}

static void draw_api_firmware_update_error_message(void) {
  const char string1[] = "Wi-Fi connected, but the firmware update download failed.";
  draw_centered_line(string1, 400);
#ifndef BOARD_TRMNL_X
  const char string2[] = "Wait, or hold the button on the back to reset.";
#else
  const char string2[] = "Wait, or tap the middle of the touch bar for Settings > Wi-Fi & Settings.";
#endif
  draw_centered_line(string2, -1);
}

static void draw_wifi_image_timeout_message(void) {
  BB_RECT rect;

  const char string1[] = "Image download timed out. Check your network connection.";
  bbep.getStringBox(string1, &rect);
#ifdef __BB_EPAPER__
  bbep.setCursor((bbep.width() - rect.w) / 2, 400);
#else
  bbep.setCursor((bbep.width() - rect.w) / 2, bbep.height() - 140 - rect.h);
#endif
  bbep.print(string1);
}

static void draw_api_image_download_error_message(void) {
  const char string1[] = "Wi-Fi connected, but the API couldn't deliver the image.";
  draw_centered_line(string1, 400);
#ifndef BOARD_TRMNL_X
  const char string2[] = "Wait, or hold the button on the back to reset.";
#else
  const char string2[] = "Wait, or tap the middle of the touch bar for Settings > Wi-Fi & Settings.";
#endif
  draw_centered_line(string2, -1);
}

static void draw_fw_update_message(void) {
  BB_RECT rect;

  const char string1[] = "Firmware update available! Starting now...";
  bbep.getStringBox(string1, &rect);
#ifdef __BB_EPAPER__
  bbep.setCursor((bbep.width() - rect.w) / 2, 400);
#else
  bbep.setCursor((bbep.width() - rect.w) / 2, bbep.height() - 140 - rect.h);
#endif
  bbep.print(string1);
}

static void draw_fw_update_failed_message(void) {
  BB_RECT rect;

  const char string1[] = "Firmware update failed. Will try again tomorrow.";
  bbep.getStringBox(string1, &rect);
#ifdef __BB_EPAPER__
  bbep.setCursor((bbep.width() - rect.w) / 2, 400);
#else
  bbep.setCursor((bbep.width() - rect.w) / 2, bbep.height() - 140 - rect.h);
#endif
  bbep.print(string1);
}

static void draw_fw_update_success_message(void) {
  BB_RECT rect;

  const char string1[] = "Firmware update complete. Device will restart...";
  bbep.getStringBox(string1, &rect);
#ifdef __BB_EPAPER__
  bbep.setCursor((bbep.width() - rect.w) / 2, 400);
#else
  bbep.setCursor((bbep.width() - rect.w) / 2, bbep.height() - 140 - rect.h);
#endif
  bbep.print(string1);
}

static void draw_qa_start_message(void) {
  const char string1[] = "Starting QA test";
  draw_centered_line(string1, 400);
}

static void draw_msg_too_big_message(void) {
  BB_RECT rect;

  const char string1[] = "The image file from this URL is too large.";
  bbep.getStringBox(string1, &rect);
#ifdef __BB_EPAPER__
  bbep.setCursor((bbep.width() - rect.w) / 2, 360);
#else
  bbep.setCursor((bbep.width() - rect.w) / 2, bbep.height() - 140 - rect.h * 4);
#endif
  bbep.println(string1);
  if (strlen(filename) > 40) {
    filename[40] = 0; // truncate and add elipses
    strcat(filename, "...");
  }
  draw_centered_line(filename, -1);

  const char string2[] = "PNG images must be at most";
  draw_centered_line(string2, -1);
#ifdef __BB_EPAPER__
  String string3 = String(MAX_IMAGE_SIZE) + String(" bytes and 1 or 2 bpp.");
#else
  String string3 = String(MAX_IMAGE_SIZE) + String(" bytes.");
#endif
  draw_centered_line(string3.c_str(), -1);
}

static void draw_msg_format_error_message(void) {
  BB_RECT rect;

  const char string1[] = "The image format is not supported.";
  bbep.getStringBox(string1, &rect);
#ifdef __BB_EPAPER__
  bbep.setCursor((bbep.width() - rect.w) / 2, 400);
#else
  bbep.setCursor((bbep.width() - rect.w) / 2, bbep.height() - 140 - rect.h);
#endif
  bbep.print(string1);
}

static void draw_test_message(void) {
  bbep.setCursor(0, 40);
  bbep.println("ABCDEFGHIYABCDEFGHIYABCDEFGHIYABCDEFGHIYABCDEFGHIY");
  bbep.println("abcdefghiyabcdefghiyabcdefghiyabcdefghiyabcdefghiy");
  bbep.println("A B C D E F G H I Y A B C D E F G H I Y A B C D E");
  bbep.println("a b c d e f g h i y a b c d e f g h i y a b c d e");
}

static void draw_fill_white_message(void) {
  Log_info("Display set to white");
#ifdef PARALLEL_EPD
  if (bbep.getMode() == BB_MODE_4BPP) {
    bbep.fillScreen(15); // in 4-bit mode, color 15 = white
  } else {
    bbep.fillScreen(BBEP_WHITE);
  }
#else
  bbep.fillScreen(BBEP_WHITE);
#endif
}

static void draw_wifi_retry_limit_message(void) {
  BB_RECT rect;

  const char string1[] = "Wi-Fi retry limit reached.";
  bbep.getStringBox(string1, &rect);
#ifdef __BB_EPAPER__
  bbep.setCursor((bbep.width() - rect.w) / 2, 340);
#else
  bbep.setCursor((bbep.width() - rect.w) / 2, bbep.height() - 140 - (rect.h * 3));
#endif
  bbep.println(string1);
  const char string2[] = "Press the button to refresh manually.";
  draw_centered_line(string2, -1);
  const char string3[] = "Hold the button to reset Wi-Fi and pick another network.";
  draw_centered_line(string3, -1);
}

static void draw_captive_wifi_timeout_message(void) {
  BB_RECT rect;

  const char string1[] = "Wi-Fi setup portal timed out.";
  bbep.getStringBox(string1, &rect);
#ifdef __BB_EPAPER__
  bbep.setCursor((bbep.width() - rect.w) / 2, 340);
#else
  bbep.setCursor((bbep.width() - rect.w) / 2, bbep.height() - 140 - (rect.h * 2));
#endif
  bbep.println(string1);
#ifdef BOARD_TRMNL_X
  const char string2[] = "Tap the touch bar to try again.";
#else
  const char string2[] = "Press the button to try again.";
#endif
  draw_centered_line(string2, -1);
}

// Message screens are 1-bit
static void begin_message_screen(void) {
  DisplayedImage::cover(); // the next wake redraws the screen the message replaces
  need_to_refresh_display = 1;
#ifdef BB_EPAPER
  display_prepare_message();
#else
  bbep.setMode(BB_MODE_1BPP); // message screens are 1-bit
#endif
}

// Draws the logo (Group5, or an uncompressed 1-bpp BMP) in the middle of the screen
static void draw_centered_logo(uint8_t *image_buffer) {
  auto width = display_width();
  auto height = display_height();
  UWORD Imagesize = ((width % 8 == 0) ? (width / 8) : (width / 8 + 1)) * height;

  if (image_buffer && *(uint16_t *)image_buffer == BB_BITMAP_MARKER) {
    // G5 compressed image
    BB_BITMAP *pBBB = (BB_BITMAP *)image_buffer;
    int x = (width - pBBB->width) / 2;
    int y = (height - pBBB->height) / 2; // center it
    if (x > 0 || y > 0) // only clear if the image is smaller than the display
    {
      bbep.fillScreen(BBEP_WHITE);
    }
    bbep.loadG5Image(image_buffer, x, y, BBEP_WHITE, BBEP_BLACK);
  } else {
#ifdef BB_EPAPER
    if (image_buffer) memcpy(bbep.getBuffer(), image_buffer + 62, Imagesize); // uncompressed 1-bpp bitmap
#endif
  }
}

static void use_message_font(void) {
#ifdef PARALLEL_EPD
  bbep.setFont(Inter_18);
#else
  bbep.setFont(nicoclean_8);
#endif
  bbep.setTextColor(BBEP_BLACK, BBEP_WHITE);
}

// Refreshes the panel with the finished status message
static void present_status_message(void) {
#ifdef BB_EPAPER
  if (!display_update_epaper(REFRESH_FULL, true, true, PLANE_0)) {
    Log_error("display_show_msg: e-paper update failed");
    bbep.freeBuffer();
    return;
  }
  bbep.freeBuffer();
#else
  Serial.println("FastEPD full update");
  bbep.fullUpdate(CLEAR_SLOW, true);
#endif
  Log_info("display_show_msg end");
}

/**
 * @brief Function to show the image with message on the display
 * @param image_buffer pointer to the uint8_t image buffer
 * @param message_type type of message that will show on the screen
 * @return none
 */
void display_show_msg(uint8_t *image_buffer, MSG message_type, const char *message_text) {
  Log_info("display_show_msg start");
  Log_info("maximum_compatibility = %d\n", apiDisplayResult.response.maximum_compatibility);
  begin_message_screen();
  draw_centered_logo(image_buffer);
  use_message_font();
  switch (message_type) {
  case OTG_TURNED_ON:
    draw_otg_turned_on_message();
    break;
  case OTG_TURNED_OFF:
    draw_otg_turned_off_message();
    break;
  case MODEM_FLASHING:
    draw_modem_flashing_message();
    break;
  case MODEM_FLASH_FAILED:
    draw_modem_flash_failed_message(message_text);
    break;
  case READY_TO_SHIP:
    draw_ready_to_ship_message();
    break;
  case SHIPPING_MODE:
    draw_shipping_mode_message();
    break;
  case WIFI_CONNECT:
    draw_wifi_connect_message();
    break;
  case WIFI_FAILED:
    draw_wifi_failed_message();
    break;
  case WIFI_INTERNAL_ERROR:
    draw_wifi_internal_error_message();
    break;
  case WIFI_WEAK:
    draw_wifi_weak_message();
    break;
  case IMAGE_DOWNLOAD_FAILED:
    draw_image_download_failed_message();
    break;
  case API_UNABLE_TO_CONNECT:
    draw_api_unable_to_connect_message();
    break;
  case API_SETUP_FAILED:
    draw_api_setup_failed_message();
    break;
  case API_SIZE_ERROR:
    draw_api_size_error_message();
    break;
  case API_FIRMWARE_UPDATE_ERROR:
    draw_api_firmware_update_error_message();
    break;
  case WIFI_IMAGE_TIMEOUT:
    draw_wifi_image_timeout_message();
    break;
  case API_IMAGE_DOWNLOAD_ERROR:
    draw_api_image_download_error_message();
    break;
  case FW_UPDATE:
    draw_fw_update_message();
    break;
  case FW_UPDATE_FAILED:
    draw_fw_update_failed_message();
    break;
  case FW_UPDATE_SUCCESS:
    draw_fw_update_success_message();
    break;
  case QA_START:
    draw_qa_start_message();
    break;
  case MSG_TOO_BIG:
    draw_msg_too_big_message();
    break;
  case MSG_FORMAT_ERROR:
    draw_msg_format_error_message();
    break;
  case TEST:
    draw_test_message();
    break;
  case FILL_WHITE:
    draw_fill_white_message();
    break;
  case WIFI_RETRY_LIMIT:
    draw_wifi_retry_limit_message();
    break;
  case CAPTIVE_WIFI_TIMEOUT:
    draw_captive_wifi_timeout_message();
    break;
  default:
    break;
  }
  present_status_message();
}

void display_show_msg_qa(const float *voltage, const float *temperature, bool qa_result) {
  Log_info("display_show_msg start");
  Log_info("maximum_compatibility = %d\n", apiDisplayResult.response.maximum_compatibility);
#ifdef BB_EPAPER
  display_prepare_message();
  bbep.fillScreen(BBEP_WHITE); // the results go on a blank screen
#else
  bbep.setMode(BB_MODE_1BPP);
  bbep.setTextColor(BBEP_BLACK, BBEP_WHITE);
#endif

  bbep.setFont(nicoclean_8); // Roboto_20);
  bbep.setTextColor(BBEP_BLACK, BBEP_WHITE);

  String voltageString = String("Initial voltage: ") + String(voltage[0], 4) + String(" V, ") +
                         String("  Final voltage: ") + String(voltage[1], 4) + String(" V, ") + String("  Diff: ") +
                         String(voltage[2], 4) + String(" V");

  String temperatureString = String("Initial temperature: ") + String(temperature[0], 4) + String(" C, ") +
                             String("  Final temperature: ") + String(temperature[1], 4) + String(" C") +
                             String("  Diff: ") + String(temperature[2], 4) + String(" C");

  draw_centered_line(voltageString.c_str(), 340);

  draw_centered_line(temperatureString.c_str(), 370);

  String qaResultInstruction = (qa_result) ? "QA passed. Press the button to clear the screen."
                                           : "QA failed. Put this board in the failure pile and use another.";

  draw_centered_line(qaResultInstruction.c_str(), 400);

  String qaResultString = (qa_result) ? "PASS" : "FAIL";
  bbep.setFont(Roboto_Black_24);
  draw_centered_line(qaResultString.c_str(), 250);

#ifdef BB_EPAPER
  if (!display_update_epaper(REFRESH_FULL, true, true, PLANE_0)) {
    Log_error("display_show_msg_qa: e-paper update failed");
    bbep.freeBuffer();
    return;
  }
  bbep.freeBuffer();
#else
  bbep.fullUpdate();
#endif
  Log_info("display_show_msg end");
  /*
const char string2[] = "PNG images must be at most";
draw_centered_line(string2, -1);
String string3 = String(MAX_IMAGE_SIZE) + String(" bytes and 1 or 2 bpp.");
draw_centered_line(string3.c_str(), -1);
*/
}

// Clears the screen to white before the Wi-Fi setup screen; false when the update failed
static bool clear_for_wifi_connect_setup(void) {
  Log_info("Display set to white");
  bbep.fillScreen(BBEP_WHITE);
#ifdef BB_EPAPER
  if (!display_update_epaper(apiDisplayResult.response.maximum_compatibility ? REFRESH_FULL : REFRESH_FAST, true, true,
                             PLANE_0)) {
    Log_error("display_show_msg: Wi-Fi connect update failed");
    bbep.freeBuffer();
    return false;
  }
#else
  bbep.fullUpdate();
#endif
  display_sleep(1000);
  return true;
}

static void draw_friendly_id_setup_message(String friendly_id, bool id) {
  BB_RECT rect;

  Log_info("friendly id case");
  const char string1[] = "Please visit trmnl.com/start";
  bbep.getStringBox(string1, &rect);
#ifdef __BB_EPAPER__
  bbep.setCursor((bbep.width() - rect.w) / 2, 400);
#else
  bbep.setCursor((bbep.width() - rect.w) / 2, bbep.height() - 140 - rect.h * 2);
#endif
  bbep.println(string1);

  String string2 = "with Friendly ID ";
  if (id) {
    string2 += friendly_id;
  }
  string2 += " to finish setup";
  draw_centered_line(string2, -1);
}

static void draw_wifi_connect_setup_message(const char *fw_version, String message) {
  BB_RECT rect;

  Log_info("wifi connect case");

  String string1 = "TRMNL firmware ";
  string1 += fw_version;
  bbep.setCursor(40, 48); // place in upper left corner
  bbep.println(string1);
  String string2 = "Connect your phone or computer to ";
  string2 += (message.length() > 0) ? "\"" + message + "\"" : String("the TRMNL");
  string2 += " Wi-Fi";
  bbep.getStringBox(string2, &rect);
#ifdef __BB_EPAPER__
  bbep.setCursor((bbep.width() - rect.w) / 2, 386);
#else
  bbep.setCursor((bbep.width() - rect.w) / 2, bbep.height() - 100 - rect.h);
#endif
  bbep.println(string2);
  const char string3[] = "or scan the QR code for help";
  draw_centered_line(string3, -1);
  const int qr_size = ((const BB_BITMAP *)wifi_connect_qr)->width; // the code for trmnl.com/setup
#ifdef __BB_EPAPER__
  bbep.loadG5Image(wifi_connect_qr, bbep.width() - 40 - qr_size, 40, BBEP_WHITE, BBEP_BLACK);
#else // bigger for X
  bbep.loadG5Image(wifi_connect_qr, bbep.width() - (qr_size * 2) - 80, 80, BBEP_WHITE, BBEP_BLACK, 2.0f);
#endif
}

static void draw_mac_not_registered_setup_message(String message) {
  auto width = display_width();
  UWORD y_start = 340;
#ifdef PARALLEL_EPD
  const uint8_t *pFont = Inter_18;
#else
  const uint8_t *pFont = nicoclean_8;
#endif
  Paint_DrawMultilineText(0, y_start, message.c_str(), width, BBEP_BLACK, BBEP_WHITE, pFont);
}

// Refreshes the panel with the finished setup message
static void present_setup_message(void) {
#ifdef BB_EPAPER
  if (!display_update_epaper(REFRESH_FULL, true, true, PLANE_0)) {
    Log_error("display_show_msg2: e-paper update failed");
    bbep.freeBuffer();
    return;
  }
  bbep.freeBuffer();
#else
  bbep.fullUpdate();
#endif
  Log_info("display_show_msg2 end");
}

/**
 * @brief Function to show the image with message on the display
 * @param image_buffer pointer to the uint8_t image buffer
 * @param message_type type of message that will show on the screen
 * @param friendly_id device friendly ID
 * @param id shows if ID exists
 * @param fw_version version of the firmware
 * @param message additional message
 * @return none
 */
void display_show_msg(uint8_t *image_buffer, MSG message_type, String friendly_id, bool id, const char *fw_version,
                      String message) {
  Log_info("Free heap in display_show_msg - %" PRIu32, ESP.getMaxAllocHeap());
  Log_info("maximum_compatibility = %d\n", apiDisplayResult.response.maximum_compatibility);
  begin_message_screen();
#ifdef BB_EPAPER
  Log_info("Free heap after bbep.allocBuffer() - %" PRIu32, ESP.getMaxAllocHeap());
#endif

  if (message_type == WIFI_CONNECT && !clear_for_wifi_connect_setup()) {
    return;
  }

  Log_info("display_show_msg2 start");
  draw_centered_logo(image_buffer);
  use_message_font();
  switch (message_type) {
  case FRIENDLY_ID:
    draw_friendly_id_setup_message(friendly_id, id);
    break;
  case WIFI_CONNECT:
    draw_wifi_connect_setup_message(fw_version, message);
    break;
  case MAC_NOT_REGISTERED:
    draw_mac_not_registered_setup_message(message);
    break;
  default:
    break;
  }
  Log_info("Start drawing...");
  present_setup_message();
}

#ifdef BB_EPAPER
// Two concentric borders: 1 px, a 2 px gap, 2 px
#define HOLD_BOX_OUTER   1
#define HOLD_BOX_GAP     2
#define HOLD_BOX_INNER   2
#define HOLD_BOX_BORDER  (HOLD_BOX_OUTER + HOLD_BOX_GAP + HOLD_BOX_INNER)
#define HOLD_BOX_MARGIN  8  // white round the box, so it shows on any image
#define HOLD_BOX_PADDING 32 // from the border to what's inside
// A rail across the top: a stop for each item, joined by tubes, with the item's name below it
#define HOLD_STOP_SIZE   26 // diameter
#define HOLD_STOP_BORDER 3
#define HOLD_TUBE_W      108 // between two stops: divisible by the steps it fills in (3 and 9)
#define HOLD_TUBE_H      12
#define HOLD_TUBE_BORDER 2
#define HOLD_ITEM_STEP   (HOLD_STOP_SIZE + HOLD_TUBE_W)
#define HOLD_ITEM_GAP    14 // from the rail to the items' names
#define HOLD_LINE_GAP    10 // from "Reset" to the text added below it
#define HOLD_HELP_GAP    40 // from the items' names to the text at the bottom

static bool hold_box_active = false;

// Which pixels of the window a refresh drives
enum HoldRefresh { HOLD_DRIVE_ALL, HOLD_DRIVE_CHANGED };

// Loads the box's own refresh waveform. bb_epaper's partial refresh drives the pixels turning white and
// then those turning black, 30 frames each (about 1.3 s in all), so the bar couldn't keep up with its
// one step a second. This drives both at once, in about 0.6 s.
static void load_hold_waveform(HoldRefresh refresh) {
  const uint8_t FRAMES = 30; // at 50 Hz, as many as bb_epaper gives each color
  const uint8_t NONE = 0x00, TO_BLACK = 0x40, TO_WHITE = 0x80;
  const bool all = refresh == HOLD_DRIVE_ALL;
  const struct {
    uint8_t cmd, drive;
  } luts[] = {
      {UC8151_LUT_VCOM, NONE},   {UC8151_LUT_WW, all ? TO_WHITE : NONE}, {UC8151_LUT_BW, TO_WHITE},
      {UC8151_LUT_WB, TO_BLACK}, {UC8151_LUT_BB, all ? TO_BLACK : NONE}, {UC8151_LUT_VCOM2, NONE},
  };
  for (const auto &lut : luts) {
    uint8_t rows[42] = {lut.drive, FRAMES, 1, 0, 0, 1}; // one row: the drive, then a frame to discharge
    bbep.writeCmd(lut.cmd);
    bbep.writeData(rows, sizeof(rows));
  }
}

static void hold_panel_cmd(uint8_t cmd, std::initializer_list<uint8_t> args) {
  uint8_t data[8];
  int n = 0;
  for (uint8_t arg : args)
    data[n++] = arg;
  bbep.writeCmd(cmd);
  if (n) bbep.writeData(data, n);
}

// Powers the panel up as bb_epaper's 1-bit partial refresh does (epd75_init_sequence_partial), for
// every temperature profile. It stays on from step to step.
static void start_hold_panel(void) {
  hold_panel_cmd(UC8151_PWR, {0x07, 0x07, 0x3f, 0x3f});
  hold_panel_cmd(0x82, {0x1e}); // VCOM DC
  hold_panel_cmd(UC8151_PON, {});
  bbep.wait();
  hold_panel_cmd(UC8151_PSR, {0x3f}); // 1-bit, waveform from the registers
  hold_panel_cmd(UC8151_TRES, {0x03, 0x20, 0x01, 0xe0});
  hold_panel_cmd(0x15, {0x00});
  hold_panel_cmd(UC8151_CDI, {0x29, 0x07}); // the new image becomes the old one after a refresh
  hold_panel_cmd(UC8151_TCON, {0x22});
}

static bool begin_hold_box(void) {
  if (hold_box_active) return true;
  // The commands and waveform are for the OG's 7.5" black and white panel, which other boards use too
  if (pDevice->panel_set != EPD_75) return false;
  display_init();
  display_prepare_message();
  start_hold_panel();
  hold_box_active = true;
  DisplayedImage::cover(); // so the image under the box is redrawn even if the server sends the same one
  return true;
}

// The rail's stop for an item, black once the item is reached
static void draw_hold_stop(int x, int y, bool reached) {
  display_fill_pill(x, y, HOLD_STOP_SIZE, HOLD_STOP_SIZE, BBEP_BLACK);
  if (reached) return;
  const int inside = HOLD_STOP_SIZE - 2 * HOLD_STOP_BORDER;
  display_fill_pill(x + HOLD_STOP_BORDER, y + HOLD_STOP_BORDER, inside, inside, BBEP_WHITE);
}

// The rail's tube after the stop at (stop_x, y), step/steps of it filled from the left. It runs on behind both stops,
// so draw those after it.
static void draw_hold_tube(int stop_x, int y, int step, int steps) {
  const int top = y + (HOLD_STOP_SIZE - HOLD_TUBE_H) / 2;
  bbep.fillRect(stop_x + HOLD_STOP_SIZE / 2, top, HOLD_ITEM_STEP, HOLD_TUBE_H, BBEP_BLACK);
  const int filled_to = stop_x + HOLD_STOP_SIZE + HOLD_TUBE_W * step / steps;
  const int end = stop_x + HOLD_ITEM_STEP + HOLD_STOP_SIZE / 2;
  if (step < steps) {
    bbep.fillRect(filled_to, top + HOLD_TUBE_BORDER, end - filled_to, HOLD_TUBE_H - 2 * HOLD_TUBE_BORDER, BBEP_WHITE);
  }
}

// Text centered on center_x
static void draw_hold_text(const char *text, int center_x, int baseline) {
  BB_RECT r;
  bbep.setCursor(0, 0);
  bbep.getStringBox(text, &r);
  bbep.drawString(text, center_x - r.w / 2, baseline);
}
#endif

// Boards with the OG's 7.5" black and white panel (EPD_75); a no-op on the rest.
// The panel (UC8179) keeps its last image through deep sleep, so only the box's window is written and
// refreshed: the rest of the screen stays. writeRegion() puts the controller in partial-window mode (PTIN), which the
// refresh keeps to the window; display_end_button_hold() takes it out (PTOU) so the next full-screen write covers the
// whole panel. The refresh doesn't wait, so the button is read while it runs.
void display_show_button_hold(int item, int step, int steps) {
#ifdef BB_EPAPER
  const char *const items[] = {"Special function", "Settings", "Reset"};
  const int item_count = sizeof(items) / sizeof(items[0]);
  const char help[] = "Hold for next, release to select";
  const char resetting[] = "Resetting..."; // the font has no ellipsis

  const bool first = !hold_box_active;
  if (!begin_hold_box()) return;
  use_message_font();

  // getStringBox() measures from the cursor (the baseline): rect.y - cursor y is the top's offset
  BB_RECT item_r, help_r;
  bbep.setCursor(0, 0);
  bbep.getStringBox(items[0], &item_r);
  bbep.getStringBox(help, &help_r);

  // The first item's name is the widest: leave room for half of it past both ends of the rail
  const int rail_w = (item_count - 1) * HOLD_ITEM_STEP + HOLD_STOP_SIZE;
  const int overhang = (item_r.w - HOLD_STOP_SIZE + 1) / 2;
  const int inset = HOLD_BOX_BORDER + HOLD_BOX_PADDING;
  const int w = rail_w + 2 * overhang + 2 * inset;
  const int h = HOLD_STOP_SIZE + HOLD_ITEM_GAP - item_r.y + HOLD_HELP_GAP + help_r.h + 2 * inset;
  const int y = (bbep.height() - h) / 2;

  // writeRegion() works in whole bytes: keep the window's x and w multiples of 8
  const int win_w = (w + 2 * HOLD_BOX_MARGIN + 7) & ~7;
  const int win_h = h + 2 * HOLD_BOX_MARGIN;
  const int win_x = ((bbep.width() - win_w) / 2) & ~7;
  const int win_y = y - HOLD_BOX_MARGIN;
  const int x = win_x + (win_w - w) / 2;

  bbep.fillRect(win_x, win_y, win_w, win_h, BBEP_WHITE);
  const int edges[] = {0, HOLD_BOX_OUTER, HOLD_BOX_OUTER + HOLD_BOX_GAP, HOLD_BOX_BORDER};
  for (int i = 0; i < 4; i++) { // black, white, black, white: each fills the inside of the last
    const int e = edges[i];
    bbep.fillRect(x + e, y + e, w - 2 * e, h - 2 * e, i % 2 ? BBEP_WHITE : BBEP_BLACK);
  }
  // From one step to the next, white only ever turns black: the rail fills and text is added, nothing is erased
  const int left = x + inset + overhang, top = y + inset;
  for (int i = 0; i < item_count - 1; i++) {
    const bool passed = i < item, current = i == item;
    draw_hold_tube(left + i * HOLD_ITEM_STEP, top, passed ? 1 : (current ? step : 0), passed ? 1 : steps);
  }
  const int baseline = top + HOLD_STOP_SIZE + HOLD_ITEM_GAP - item_r.y;
  for (int i = 0; i < item_count; i++) {
    const int stop_x = left + i * HOLD_ITEM_STEP, center_x = stop_x + HOLD_STOP_SIZE / 2;
    draw_hold_stop(stop_x, top, i <= item);
    draw_hold_text(items[i], center_x, baseline);
    if (i == item && i == item_count - 1) { // the reset, which doesn't wait for a release
      draw_hold_text(resetting, center_x, baseline + HOLD_LINE_GAP - item_r.y);
    }
  }
  draw_hold_text(help, x + w / 2, baseline + HOLD_HELP_GAP - help_r.y);

  bbep.writeRegion(win_x, win_y, win_w, win_h, PLANE_0);
  // The first box goes over any image, grayscale included, so every pixel of it is driven. After that
  // the panel knows what the window shows.
  load_hold_waveform(first ? HOLD_DRIVE_ALL : HOLD_DRIVE_CHANGED);
  hold_panel_cmd(UC8151_DRF, {0x00});
  Log_info("Button hold item %d, progress %d/%d", item, step, steps);
#endif
}

bool display_button_hold_busy(void) {
#ifdef BB_EPAPER
  return hold_box_active && bbep.isBusy();
#else
  return false;
#endif
}

void display_end_button_hold(void) {
#ifdef BB_EPAPER
  if (!hold_box_active) return;
  bbep.wait();
  bbep.writeCmd(UC8151_PTOU);
  bbep.freeBuffer();
  hold_box_active = false;
#endif
}
