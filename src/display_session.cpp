#include <ArduinoLog.h>
#include <Preferences.h>
#include <WiFi.h>
#include <api-client/header.h>
#include <api-client/request_headers.h>
#include <app_logger.h>
#include <battery.h>
#include <bl.h>
#include <bmp.h>
#include <config.h>
#include <device_id.h>
#include <display.h>
#include <display_session.h>
#include <filesystem.h>
#include <globals.h>
#include <http_result_handling.h>
#include <logging_parcers.h>
#include <png.h>
#include <power.h>
#include <refresh_interval.h>
#include <services/http_retry_request.h>
#include <special_function.h>
#include <status_screens.h>
#include <trmnl_log.h>
#include <types.h>
#include <wifi_network.h>

#include "displayed_image.h"

#ifdef BOARD_TRMNL_FRAME
#include <draw_watch.h>
#endif

#ifdef BOARD_TRMNL_X
#include <touchbar_actions.h>

#include "touchbar_gesture.h"
#endif

// --- Helpers / tables still owned by bl.cpp ---
void showMessageWithLogo(MSG message_type);

static void writeSpecialFunction(SPECIAL_FUNCTION function) {
  if (preferences.isKey(PREFERENCES_SF_KEY)) {
    Log.info("%s [%d]: SF saved. Reading...\r\n", __FILE__, __LINE__);
    if ((SPECIAL_FUNCTION)preferences.getUInt(PREFERENCES_SF_KEY, 0) == function) {
      Log.info("%s [%d]: No need to re-write\r\n", __FILE__, __LINE__);
    } else {
      Log.info("%s [%d]: Writing new special function\r\n", __FILE__, __LINE__);
      bool res = preferences.putUInt(PREFERENCES_SF_KEY, function);
      if (res)
        Log.info("%s [%d]: Written new special function successfully\r\n", __FILE__, __LINE__);
      else
        Log.error("%s [%d]: Writing new special function failed\r\n", __FILE__, __LINE__);
    }
  } else {
    Log.error("%s [%d]: SF not saved\r\n", __FILE__, __LINE__);
    bool res = preferences.putUInt(PREFERENCES_SF_KEY, function);
    if (res)
      Log.info("%s [%d]: Written new special function successfully\r\n", __FILE__, __LINE__);
    else
      Log.error("%s [%d]: Writing new special function failed\r\n", __FILE__, __LINE__);
  }
}

// A panel or allocation failure says nothing about the cached bytes. Only discard a bad decode.
static https_request_err_e drawFailure(ImageDrawResult result, const char *cachedPath = nullptr) {
  if (result == ImageDrawResult::NoMemory) return HTTPS_OUT_OF_MEMORY;
  if (result == ImageDrawResult::PanelFailed) return HTTPS_DISPLAY_FAILED;
  if (cachedPath) filesystem_file_delete(cachedPath);
  return HTTPS_WRONG_IMAGE_FORMAT;
}

// Keep the last good cache entry through allocation and transient filesystem failures.
static https_request_err_e readCachedFrame(const char *path, uint8_t **data, size_t &size) {
  FileReadError error;
  size = filesystem_read_and_allocate(path, data, &error);
  if (size) return HTTPS_NO_ERR;
  if (error == FileReadError::NoMemory) return HTTPS_OUT_OF_MEMORY;
  if (error == FileReadError::InvalidData) filesystem_file_delete(path);
  return HTTPS_WRONG_IMAGE_SIZE;
}

// Rewind and send-to-me draw their own frame. Do not re-enter the playlist cache path.
static https_request_err_e redrawCachedFrame(const char *path) {
  uint8_t *data = nullptr;
  size_t size;
  const auto read = readCachedFrame(path, &data, size);
  if (read != HTTPS_NO_ERR) return read;
  bool reversed = false;
  const bool bitmap = !strcmp(path, "/last.bmp") || !strcmp(path, "/current.bmp");
  const bool invalidBmp = bitmap && parseBMPHeader(data, size, reversed) != BMP_NO_ERR;
  const auto draw = invalidBmp ? ImageDrawResult::InvalidImage : display_show_image(data, size, true);
  free(data);
  if (draw != ImageDrawResult::Shown) return drawFailure(draw, path);
  need_to_refresh_display = 1;
  return HTTPS_NO_ERR;
}

https_request_err_e handleApiDisplayResponse(ApiDisplayResponse &apiResponse) {
  https_request_err_e result = HTTPS_NO_ERR;
  status = false;
  filename[0] = '\0';
  if (apiResponse.image_url.length() >= sizeof(filename)) return HTTPS_RESPONSE_CODE_INVALID;
  apiResponse.image_url.toCharArray(filename, sizeof(filename));

  if (apiResponse.verbose_logging.length() > 0) {
    bool enabled = (apiResponse.verbose_logging == "debug");
    if (enabled != get_verbose_logging()) {
      write_verbose_logging(enabled);
    }
  }

  if (apiResponse.features_present) featureFlags.apply(apiResponse.features);

  if (special_function == SF_NONE) {
    uint64_t request_status = apiResponse.status;
    Log.info("%s [%d]: status: %d\r\n", __FILE__, __LINE__, request_status);
    switch (request_status) {
    case 0: {
      String image_url = apiResponse.image_url;
      uint64_t rate = apiResponse.refresh_rate;
      reset_firmware = apiResponse.reset_firmware;

      bool sleep_5_seconds = false;

      writeSpecialFunction(apiResponse.special_function);

      if (image_url.length() > 0) {
        Log.info("%s [%d]: image_url: %s\r\n", __FILE__, __LINE__, image_url.c_str());
        Log.info("%s [%d]: image url end with: %d\r\n", __FILE__, __LINE__, image_url.endsWith("/setup-logo.bmp"));

        // check if plugin is applied
        bool flag = preferences.getBool(PREFERENCES_DEVICE_REGISTERED_KEY, false);
        Log.info("%s [%d]: flag: %d\r\n", __FILE__, __LINE__, flag);

        if (apiResponse.filename == "empty_state") {
          Log.info("%s [%d]: End with empty_state\r\n", __FILE__, __LINE__);
          if (!flag) {
            // draw received logo
            status = true;
            // set flag to true
            if (preferences.getBool(PREFERENCES_DEVICE_REGISTERED_KEY, false) !=
                true) // check the flag to avoid the re-writing
            {
              bool res = preferences.putBool(PREFERENCES_DEVICE_REGISTERED_KEY, true);
              if (res)
                Log.info("%s [%d]: Flag written true successfully\r\n", __FILE__, __LINE__);
              else
                Log.error("%s [%d]: Flag writing failed\r\n", __FILE__, __LINE__);
            }
          } else {
            // don't draw received logo
            status = false;
          }
          // sleep 5 seconds
          sleep_5_seconds = true;
        } else {
          Log.info("%s [%d]: End with NO empty_state\r\n", __FILE__, __LINE__);
          refreshInterval.resetFastPollStreak();
          if (flag) {
            if (preferences.getBool(PREFERENCES_DEVICE_REGISTERED_KEY, false) !=
                false) // check the flag to avoid the re-writing
            {
              bool res = preferences.putBool(PREFERENCES_DEVICE_REGISTERED_KEY, false);
              if (res)
                Log.info("%s [%d]: Flag written false successfully\r\n", __FILE__, __LINE__);
              else
                Log.error("%s [%d]: Flag writing failed\r\n", __FILE__, __LINE__);
            }
          }
          // Using filename from API response
          new_filename = apiResponse.filename;

          // Print the extracted string
          Log.info("%s [%d]: New filename - %s\r\n", __FILE__, __LINE__, new_filename.c_str());
          if (!filesystem_fixed_file_exists(new_filename)) {
            Log.info("%s [%d]: New image. Download and show it.\r\n", __FILE__, __LINE__);
            status = true;
            bUsedCachedImage = false;
          } else {
            Log.info("%s [%d]: Old image. Read from FLASH and show it.\r\n", __FILE__, __LINE__);
            status = false;
            bUsedCachedImage = true;
            result = HTTPS_SUCCESS;
          }
        }
      }
      Log.info("%s [%d]: refresh_rate: %d\r\n", __FILE__, __LINE__, rate);
      refreshInterval.applyServerRate(rate);

      if (reset_firmware) {
        Log.info("%s [%d]: Reset status is true\r\n", __FILE__, __LINE__);
      }

      if (apiResponse.update_firmware && apiResponse.firmware_url.length() > 0) result = HTTPS_SUCCESS;
      if (reset_firmware) result = HTTPS_RESET;
      if (sleep_5_seconds) result = HTTPS_PLUGIN_NOT_ATTACHED;
      Log.info("%s [%d]: result - %s\r\n", __FILE__, __LINE__, https_request_err_str(result));
    } break;
    case 202: {
      result = HTTPS_NO_REGISTER;
      refreshInterval.applyFastPoll();
      status = false;
    } break;
    case 500: {
      result = HTTPS_RESET;
      refreshInterval.applyFastPoll();
      status = false;
    } break;

    default:
      break;
    }
  } else if (special_function != SF_NONE) {
    uint64_t request_status = apiResponse.status;
    Log.info("%s [%d]: status: %d\r\n", __FILE__, __LINE__, request_status);
    switch (request_status) {
    case 0: {
      switch (special_function) {
      case SF_IDENTIFY: {
        String action = apiResponse.action;
        if (action.equals("identify")) {
          Log.info("%s [%d]:Identify success\r\n", __FILE__, __LINE__);
          String image_url = apiResponse.image_url;
          if (image_url.length() > 0) {
            Log.info("%s [%d]: image_url: %s\r\n", __FILE__, __LINE__, image_url.c_str());
            Log.info("%s [%d]: image url end with: %d\r\n", __FILE__, __LINE__, image_url.endsWith("/setup-logo.bmp"));

            // check if plugin is applied
            bool flag = preferences.getBool(PREFERENCES_DEVICE_REGISTERED_KEY, false);
            Log.info("%s [%d]: flag: %d\r\n", __FILE__, __LINE__, flag);

            if (apiResponse.filename == "empty_state") {
              Log.info("%s [%d]: End with empty_state\r\n", __FILE__, __LINE__);
              if (!flag) {
                // draw received logo
                status = true;
                // set flag to true
                if (preferences.getBool(PREFERENCES_DEVICE_REGISTERED_KEY, false) !=
                    true) // check the flag to avoid the re-writing
                {
                  bool res = preferences.putBool(PREFERENCES_DEVICE_REGISTERED_KEY, true);
                  if (res)
                    Log.info("%s [%d]: Flag written true successfully\r\n", __FILE__, __LINE__);
                  else
                    Log.error("%s [%d]: Flag writing failed\r\n", __FILE__, __LINE__);
                }
              } else {
                status = false;
              }
            } else {
              Log.info("%s [%d]: End with NO empty_state\r\n", __FILE__, __LINE__);
              if (flag) {
                if (preferences.getBool(PREFERENCES_DEVICE_REGISTERED_KEY, false) !=
                    false) // check the flag to avoid the re-writing
                {
                  bool res = preferences.putBool(PREFERENCES_DEVICE_REGISTERED_KEY, false);
                  if (res)
                    Log.info("%s [%d]: Flag written false successfully\r\n", __FILE__, __LINE__);
                  else
                    Log.error("%s [%d]: Flag writing failed\r\n", __FILE__, __LINE__);
                }
              }
              status = true;
            }
          }
        } else {
          Log.error("%s [%d]: identify failed\r\n", __FILE__, __LINE__);
        }
      } break;
      case SF_SLEEP: {
        String action = apiResponse.action;
        if (action.equals("sleep")) {
          uint64_t rate = apiResponse.refresh_rate;
          Log.info("%s [%d]: refresh_rate: %d\r\n", __FILE__, __LINE__, rate);
          refreshInterval.applyServerRate(rate);
          status = false;
          result = HTTPS_SUCCESS;
          Log.info("%s [%d]: sleep success\r\n", __FILE__, __LINE__);
        } else {
          Log.error("%s [%d]: sleep failed\r\n", __FILE__, __LINE__);
          // need to add error
        }
      } break;
      case SF_ADD_WIFI: {
        String action = apiResponse.action;
        if (action.equals("add_wifi")) {
          status = false;
          result = HTTPS_SUCCESS;
          Log.info("%s [%d]: Add wifi success\r\n", __FILE__, __LINE__);
        } else {
          Log.error("%s [%d]: Add wifi failed\r\n", __FILE__, __LINE__);
        }
      } break;
      case SF_RESTART_PLAYLIST: {
        String action = apiResponse.action;
        if (action.equals("restart_playlist")) {
          Log.info("%s [%d]:Restart playlist success\r\n", __FILE__, __LINE__);
          String image_url = apiResponse.image_url;
          if (image_url.length() > 0) {
            Log.info("%s [%d]: image_url: %s\r\n", __FILE__, __LINE__, image_url.c_str());
            Log.info("%s [%d]: image url end with: %d\r\n", __FILE__, __LINE__, image_url.endsWith("/setup-logo.bmp"));

            // check if plugin is applied
            bool flag = preferences.getBool(PREFERENCES_DEVICE_REGISTERED_KEY, false);
            Log.info("%s [%d]: flag: %d\r\n", __FILE__, __LINE__, flag);

            if (apiResponse.filename == "empty_state") {
              Log.info("%s [%d]: End with empty_state\r\n", __FILE__, __LINE__);
              if (!flag) {
                // draw received logo
                status = true;
                // set flag to true
                if (preferences.getBool(PREFERENCES_DEVICE_REGISTERED_KEY, false) !=
                    true) // check the flag to avoid the re-writing
                {
                  bool res = preferences.putBool(PREFERENCES_DEVICE_REGISTERED_KEY, true);
                  if (res)
                    Log.info("%s [%d]: Flag written true successfully\r\n", __FILE__, __LINE__);
                  else
                    Log.error("%s [%d]: Flag writing failed\r\n", __FILE__, __LINE__);
                }
              } else {
                // don't draw received logo
                status = false;
              }
            } else {
              Log.info("%s [%d]: End with NO empty_state\r\n", __FILE__, __LINE__);
              if (flag) {
                if (preferences.getBool(PREFERENCES_DEVICE_REGISTERED_KEY, false) !=
                    false) // check the flag to avoid the re-writing
                {
                  bool res = preferences.putBool(PREFERENCES_DEVICE_REGISTERED_KEY, false);
                  if (res)
                    Log.info("%s [%d]: Flag written false successfully\r\n", __FILE__, __LINE__);
                  else
                    Log.error("%s [%d]: Flag writing failed\r\n", __FILE__, __LINE__);
                }
              }
              status = true;
            }
          }
        } else {
          Log.error("%s [%d]: Restart playlist failed\r\n", __FILE__, __LINE__);
        }
      } break;
      case SF_REWIND: {
        String action = apiResponse.action;
        if (action.equals("rewind")) {
          return redrawCachedFrame(filesystem_file_exists("/last.bmp") ? "/last.bmp" : "/last.png");
        } else if (action.equals("guest_mode") && apiResponse.image_url.length() > 0) {
          // Server returned previous screen, or a guest-mode screen; attempt to display from cache
          Log_info("Rewind: server sent the previous screen %s", apiResponse.filename.c_str());
          new_filename = apiResponse.filename;
          if (filesystem_fixed_file_exists(new_filename)) {
            status = false;
            bUsedCachedImage = true;
            result = HTTPS_SUCCESS;
          } else {
            status = true;
            bUsedCachedImage = false;
          }
          refreshInterval.applyServerRate(apiResponse.refresh_rate);
        } else {
          Log.error("%s [%d]: rewind failed\r\n", __FILE__, __LINE__);
        }
      } break;
      case SF_SEND_TO_ME: {
        String action = apiResponse.action;

        if (action.equals("send_to_me")) {
          status = false;
          const char *path = filesystem_file_exists(DisplayedImage::get()) ? DisplayedImage::get() : "/current.bmp";
          return redrawCachedFrame(path);
        } else {
          Log.error("%s [%d]: send_to_me failed\r\n", __FILE__, __LINE__);
        }
      } break;
      case SF_GUEST_MODE:
      case SF_TOGGLE_HOLD: { // the server answers toggle_hold as guest_mode
        String action = apiResponse.action;
        if (action.equals("guest_mode")) {
          Log.info("%s [%d]:Guest Mode success\r\n", __FILE__, __LINE__);
          String image_url = apiResponse.image_url;
          uint64_t rate = apiResponse.refresh_rate;
          if (image_url.length() > 0) {
            Log.info("%s [%d]: image_url: %s\r\n", __FILE__, __LINE__, image_url.c_str());
            Log.info("%s [%d]: image url end with: %d\r\n", __FILE__, __LINE__, image_url.endsWith("/setup-logo.bmp"));

            // check if plugin is applied
            bool flag = preferences.getBool(PREFERENCES_DEVICE_REGISTERED_KEY, false);
            Log.info("%s [%d]: flag: %d\r\n", __FILE__, __LINE__, flag);

            if (apiResponse.filename == "empty_state") {
              Log.info("%s [%d]: End with empty_state\r\n", __FILE__, __LINE__);
              if (!flag) {
                // draw received logo
                status = true;
                // set flag to true
                if (preferences.getBool(PREFERENCES_DEVICE_REGISTERED_KEY, false) !=
                    true) // check the flag to avoid the re-writing
                {
                  bool res = preferences.putBool(PREFERENCES_DEVICE_REGISTERED_KEY, true);
                  if (res)
                    Log.info("%s [%d]: Flag written true successfully\r\n", __FILE__, __LINE__);
                  else
                    Log.error("%s [%d]: Flag writing failed\r\n", __FILE__, __LINE__);
                }
              } else {
                // don't draw received logo
                status = false;
              }
            } else {
              Log.info("%s [%d]: End with NO empty_state\r\n", __FILE__, __LINE__);
              if (flag) {
                if (preferences.getBool(PREFERENCES_DEVICE_REGISTERED_KEY, false) !=
                    false) // check the flag to avoid the re-writing
                {
                  bool res = preferences.putBool(PREFERENCES_DEVICE_REGISTERED_KEY, false);
                  if (res)
                    Log.info("%s [%d]: Flag written false successfully\r\n", __FILE__, __LINE__);
                  else
                    Log.error("%s [%d]: Flag writing failed\r\n", __FILE__, __LINE__);
                }
              }
              status = true;
            }
          }
          refreshInterval.applyServerRate(rate);
        } else {
          Log.error("%s [%d]: Guest Mode failed\r\n", __FILE__, __LINE__);
        }
      } break;
      default:
        break;
      }
    } break;
    case 202: {
      result = HTTPS_NO_REGISTER;
      refreshInterval.applyFastPoll();
      status = false;
    } break;
    case 500: {
      result = HTTPS_RESET;
      refreshInterval.applyFastPoll();
      status = false;
    } break;

    default:
      break;
    }
  }
  return result;
}

static ApiDisplayInputs loadApiDisplayInputs(Preferences &preferences, float batteryVoltage) {
  ApiDisplayInputs inputs = createApiHeaders();
  inputs.baseUrl = preferences.getString(PREFERENCES_API_URL, API_BASE_URL);
  inputs.batteryVoltage = batteryVoltage; // read before the display and WiFi were turned on
  last_wifi_rssi = inputs.rssi;
  Log.info("%s [%d]: baseUrl from preferences: %s\r\n", __FILE__, __LINE__, inputs.baseUrl.c_str());
  return inputs;
}

// Verified partial refresh requires both images to pass the SHA-256 check.
// Other profiles retain their existing playlist behavior.
static bool comparisonCandidate(const char *path) {
#if defined(TRMNL_FASTEPD_PARTIAL) && defined(TRMNL_VERIFIED_PARTIAL_REFRESH)
  return image_hash::isPath(path);
#else
  return true;
#endif
}

https_request_err_e downloadAndShow(float batteryVoltage) {
  image_err_e png_res = PNG_DECODE_ERR;
  bmp_err_e bmp_res = BMP_NOT_BMP;
  auto apiDisplayInputs = loadApiDisplayInputs(preferences, batteryVoltage);

  // Retries, redirects and the transport (Wi-Fi vs. TRMNL X modem) are handled inside
  // HttpRetryRequest, via fetchApiDisplay(). The result stays in the global for display.cpp
  // and the OTA check.
  apiDisplayResult = fetchApiDisplay(apiDisplayInputs);
  if (apiDisplayResult.error != HTTPS_NO_ERR) return apiDisplayResult.error;
  last_panel_power_on_ms = 0; // the server has it; a wake that does not draw must not send it again
#ifdef BOARD_TRMNL_FRAME
  drawWatchReported();
#endif

  https_request_err_e result = handleApiDisplayResponse(apiDisplayResult.response);
  if (requestIsFailure(result)) return result;
  if (apiDisplayResult.response.filename.startsWith("screen_wiper")) {
    // Guard against re-fetching forever if the wiper is the only playlist item
    static bool wiped_this_wake = false;
    if (wiped_this_wake) {
      Log_info("Screen wiper returned again; not wiping twice in one wake");
      return result; // leave the wiped (white) screen as-is
    }
    wiped_this_wake = true;
    Log_info("Detected screen wiper filename: %s, clearing display...", apiDisplayResult.response.filename.c_str());
    display_wipe();
    // Wiping leaves the screen blank; fetch and show the next playlist item
    // right away instead of waiting for the next scheduled refresh.
    Log_info("Screen wipe complete, fetching next playlist item");
    return downloadAndShow(batteryVoltage);
  }

  if (!status && result == HTTPS_SUCCESS) { // this means we already have this image stored in SPIFFS
    char szTemp[IMAGE_PATH_SIZE];
    filesystem_fix_filename(apiDisplayResult.response.filename.c_str(), szTemp);
    bool unchanged = DisplayedImage::matches(szTemp);
#if defined(TRMNL_FASTEPD_PARTIAL) && defined(TRMNL_VERIFIED_PARTIAL_REFRESH)
    if (unchanged && image_hash::isPath(szTemp)) unchanged = display_can_skip_verified();
#endif
    if (unchanged) {
      // We just displayed the same image, don't refresh the display
      Log.info("%s [%d]: The image hasn't changed since the last wakeup, don't refresh the display.\r\n", __FILE__,
               __LINE__);
      buffer = nullptr;
      return result;
    }
    if (!filesystem_file_exists(szTemp)) {
#ifdef PARALLEL_EPD
      // A BMP fallback can never satisfy a content-addressed PNG request.
      if (image_hash::isPath(szTemp)) return HTTPS_WRONG_IMAGE_SIZE;
#endif
      // BMPs aren't cached under their filename (e.g. after a sleep special function); redraw /current.bmp
      buffer = nullptr;
      size_t current_size = 0;
      if (filesystem_file_exists("/current.bmp")) {
        current_size = filesystem_read_and_allocate("/current.bmp", &buffer);
      }
      if (!buffer || current_size == 0) {
        Log_info("%s isn't cached; keeping the current screen", szTemp);
        if (buffer) free(buffer);
        buffer = nullptr;
        return result;
      }
      Log_info("%s isn't cached; showing /current.bmp", szTemp);
      bool reversed = false;
      const auto draw = parseBMPHeader(buffer, current_size, reversed) == BMP_NO_ERR
                          ? display_show_image(buffer, current_size, true)
                          : ImageDrawResult::InvalidImage;
      free(buffer);
      buffer = nullptr;
      if (draw != ImageDrawResult::Shown) return drawFailure(draw, "/current.bmp");
      DisplayedImage::remember(szTemp);
      return result;
    }
    Log.info("%s [%d]: Reading %s from SPIFFS\r\n", __FILE__, __LINE__, szTemp);
    size_t content_size;
    const auto read = readCachedFrame(szTemp, &buffer, content_size);
    if (read != HTTPS_NO_ERR) return read;
    Log.info("%s [%d]: Decoding image...\r\n", __FILE__, __LINE__);
    const auto draw = display_show_image(buffer, content_size, true, false, comparisonCandidate(szTemp));
    free(buffer);
    buffer = nullptr;
    if (draw != ImageDrawResult::Shown) return drawFailure(draw, szTemp);
    DisplayedImage::remember(szTemp); // current image becomes the previous image
      // Rotate NVS path keys: last ← current ← szTemp
    String _curPath = preferences.getString(PREFERENCES_CURRENT_PATH_KEY, "");
    String _lastPath = preferences.getString(PREFERENCES_LAST_PATH_KEY, "");
    if (!_curPath.isEmpty() && (_curPath != String(szTemp) || _lastPath.isEmpty()))
      preferences.putString(PREFERENCES_LAST_PATH_KEY, _curPath);
    preferences.putString(PREFERENCES_CURRENT_PATH_KEY, String(szTemp));
#ifdef BOARD_TRMNL_X
    update_playlist_order(preferences, szTemp, _curPath.c_str());
#endif
    preferences.putString(PREFERENCES_BROWSE_PATH_KEY, String(szTemp));
    return result;
  }

  if (!(status && !reset_firmware)) return result; // nothing new to download

  status = false;

  // A 202 carries no image_url, so filename is still empty here. HTTPClient::begin() rejects
  // that and the fetch below would report it as an API failure over the friendly ID screen.
  if (filename[0] == '\0') return result;

#ifdef BOARD_TRMNL_X
  if (touchbar_has_pending_indicator()) showTouchbarLoading(); // the tapped screen isn't cached
#endif

  HttpRetryRequestConfig imageConfig;
  imageConfig.url = filename;
  imageConfig.apiBaseUrl = apiDisplayInputs.baseUrl; // ID / Access-Token only go to the API server
  imageConfig.headers = buildImageHeaders(apiDisplayInputs);
  imageConfig.readTimeoutSeconds = apiDisplayResult.response.image_url_timeout;

  HttpRetryRequest imageRequest(imageConfig);
  https_request_err_e fetchResult = imageRequest.execute();
  if (fetchResult == HTTPS_RESPONSE_CODE_INVALID)
    fetchResult = HTTPS_IMAGE_DOWNLOAD_FAILED; // dedicated screen: the API answered, the image host did not
  if (fetchResult != HTTPS_NO_ERR) {
    Log_info("Returned result - %s", https_request_err_str(fetchResult));
    return fetchResult;
  }

  // imageRequest owns the body; the global `buffer` only borrows it for the decode tail below and
  // must not outlive this function. The guard nulls it on every exit path.
  buffer = imageRequest.body();
  uint32_t content_size = imageRequest.bodySize();
  struct BufferGuard {
    ~BufferGuard() { buffer = nullptr; }
  } bufferGuard;

  if (!buffer || !content_size) return HTTPS_WRONG_IMAGE_SIZE;
  bool isPNG = imageRequest.contentType() == "image/png";
  bool isJPEG = imageRequest.contentType() == "image/jpeg";
  if (content_size >= 2 && buffer[0] == 'B' && buffer[1] == 'M') {
    isPNG = false;
    isJPEG = false;
    Log.info("BMP file detected");
  }

  submitStoredLogs();

  if (stay_awake_for_touchbar) {
    Log.info("Received successfully; staying awake for touch bar taps");
  } else {
    WiFi.disconnect(true); // no need for WiFi, save power starting here
    Log.info("%s [%d]: Received successfully; WiFi off.\r\n", __FILE__, __LINE__);
  }

  char imagePath[IMAGE_PATH_SIZE];
  filesystem_fix_filename(apiDisplayResult.response.filename.c_str(), imagePath);
#ifdef PARALLEL_EPD
  // Reject before parsing, driving the panel, evicting old files, or publishing the cache entry.
  if (!filesystem_verify_image(imagePath, buffer, content_size)) return HTTPS_WRONG_IMAGE_FORMAT;
#endif
  bool image_reverse = false;
  if (isPNG)
    png_res = parsePNGHeader(buffer, content_size); // the decoder reports nothing back
  else if (isJPEG) {
    if (content_size < 4 || buffer[0] != 0xff || buffer[1] != 0xd8) return HTTPS_WRONG_IMAGE_FORMAT;
    png_res = PNG_NO_ERR;
  }
  if (png_res == PNG_NO_ERR && (isPNG || isJPEG)) {
    Log.info("%s [%d]: Decoding %s\r\n", __FILE__, __LINE__, (isPNG) ? "png" : "jpeg");
    const auto draw = display_show_image(buffer, content_size, true, false, comparisonCandidate(imagePath));
    if (draw != ImageDrawResult::Shown) return drawFailure(draw);
    if (!writeImageToFile(imagePath, buffer, content_size, true)) {
      // The panel changed but there is no durable copy. Keep the old NVS paths for recovery.
      return result == HTTPS_PLUGIN_NOT_ATTACHED ? result : HTTPS_SUCCESS;
    }
    DisplayedImage::remember(imagePath); // current image becomes the previous image
    String _curPath = preferences.getString(PREFERENCES_CURRENT_PATH_KEY, "");
    String _lastPath = preferences.getString(PREFERENCES_LAST_PATH_KEY, "");
    if (!_curPath.isEmpty() && (_curPath != String(imagePath) || _lastPath.isEmpty()))
      preferences.putString(PREFERENCES_LAST_PATH_KEY, _curPath);
    preferences.putString(PREFERENCES_CURRENT_PATH_KEY, String(imagePath));
#ifdef BOARD_TRMNL_X
    update_playlist_order(preferences, imagePath, _curPath.c_str());
#endif
    preferences.putString(PREFERENCES_BROWSE_PATH_KEY, String(imagePath));
  } else if (!isPNG && !isJPEG) {
    bmp_res = parseBMPHeader(buffer, content_size, image_reverse);
    if (bmp_res != BMP_NO_ERR) return HTTPS_WRONG_IMAGE_FORMAT;
    Log.info("%s [%d]: BMP Parsing result: %d\r\n", __FILE__, __LINE__, bmp_res);
  }
  Serial.println();
  String png_error;

  switch (png_res) {
  case PNG_NO_ERR: {
    // Using filename from API response
    new_filename = apiDisplayResult.response.filename;

    // Print the extracted string
    Log.info("%s [%d]: New filename - %s\r\n", __FILE__, __LINE__, new_filename.c_str());

    if (result != HTTPS_PLUGIN_NOT_ATTACHED) result = HTTPS_SUCCESS;
  } break;
  case PNG_WRONG_FORMAT: {
    png_error = "Wrong image format. Did not pass signature check";
  } break;
  case PNG_BAD_SIZE: {
    png_error = "IMAGE width, height or size are invalid";
  } break;
  case PNG_DECODE_ERR: {
    png_error = "could not decode png image";
  } break;
  case PNG_MALLOC_FAILED: {
    png_error = "could not allocate memory for png image decoder";
  } break;
  default:
    break;
  }

  if (bmp_res == BMP_NO_ERR) {
    Log.info("Free heap at before display - %d", ESP.getMaxAllocHeap());
    const auto draw = display_show_image(buffer, content_size, true);
    if (draw != ImageDrawResult::Shown) return drawFailure(draw);
    // The panel borrows the download buffer. Restore the BMP rows and polarity before caching it.
    if (!filesystem_file_exists("/current.png") && bmpSwapPixelLayout(buffer, content_size))
      writeImageToFile("/current.bmp", buffer, content_size);
    DisplayedImage::remember(imagePath);

    // Using filename from API response
    new_filename = apiDisplayResult.response.filename;

    // Print the extracted string
    Log.info("%s [%d]: New filename - %s\r\n", __FILE__, __LINE__, new_filename.c_str());

    if (result != HTTPS_PLUGIN_NOT_ATTACHED) result = HTTPS_SUCCESS;
  }

  if (isPNG && png_res != PNG_NO_ERR) {
    Log_error_submit("error parsing image file - %s", png_error.c_str());

    return HTTPS_WRONG_IMAGE_FORMAT;
  }

  Log_info("Returned result - %s", https_request_err_str(result));

  return result;
}
