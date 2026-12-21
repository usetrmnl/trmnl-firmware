#include <Arduino.h>
#include <config.h>
#include <filesystem.h>
#include <inttypes.h>
#ifdef PARALLEL_EPD
#include <image_cache.h>
#include <mbedtls/sha256.h>

#include "displayed_image.h"
#endif
#include <trmnl_log.h>

#if defined(PARALLEL_EPD)
#include <LittleFS.h>
#include <atomic_image.h>
#define FS LittleFS
#else
#include <SPIFFS.h>
#define FS SPIFFS
#endif

/**
 * @brief Function to init the filesystem
 * @param none
 * @return bool result
 */
bool filesystem_init(void) {
#ifdef BOARD_TRMNL_X
  // An X also stores the modem recovery image here. Run uncached on a
  // transient mount fault and retry at the next normal wake.
  if (!FS.begin(false)) {
    Log_error_serial("LittleFS unavailable, continuing without image cache");
    return false;
  }
  return true;
#else
  if (!FS.begin(true)) {
    Log_fatal("Failed to mount filesystem");
    ESP.restart();
    return false;
  } else {
    Log_info("Filesystem mounted");
    return true;
  }
#endif
}

/**
 * @brief Function to de-init the filesystem
 * @param none
 * @return none
 */
void filesystem_deinit(void) { FS.end(); }

/**
 * @brief Function to read a file into a newly allocated buffer
 * @param name filename
 * @param out_buffer pointer to pointer of the output buffer
 * @return filesize in bytes or 0 if failed
 */
size_t filesystem_read_and_allocate(const char *name, uint8_t **out_buffer, FileReadError *error) {
  if (error) *error = FileReadError::Unavailable;
  *out_buffer = nullptr;
  uint8_t *buffer;
  size_t size;

  if (FS.exists(name)) {
    Log_info("file %s exists", name);
    File file = FS.open(name, FILE_READ);
    if (file) {
      size = file.size();
      if (size == 0) {
        if (error) *error = FileReadError::InvalidData;
        Log_error("File %s is empty", name);
        file.close();
        return 0;
      }
#ifdef CONFIG_SPIRAM
      buffer = (uint8_t *)ps_malloc(size);
#else
      buffer = (uint8_t *)malloc(size);
#endif
      if (!buffer) {
        if (error) *error = FileReadError::NoMemory;
        Log_error("Failed to allocate %d bytes", (int)size);
        file.close();
        return 0;
      }
      if (file.readBytes((char *)buffer, size) != size) {
        free(buffer);
        file.close();
        return 0;
      }
      file.close();
#ifdef PARALLEL_EPD
      // Also covers FastEPD's previous frame, which is restored without an API response.
      if (!filesystem_verify_image(name, buffer, size)) {
        if (error) *error = FileReadError::InvalidData;
        free(buffer);
        return 0;
      }
#endif
      *out_buffer = buffer;
      return size;
    } else {
      Log_error("File %s open error", name);
      return 0;
    }
  } else {
    Log_info("file %s doesn\'t exist", name);
  }
  return 0;
} /* filesystem_read_and_allocate() */

/**
 * @brief Function to read data from file
 * @param name filename
 * @param out_buffer pointer to output buffer
 * @return result - true if success; false - if failed
 */
bool filesystem_read_from_file(const char *name, uint8_t *out_buffer, size_t size) {
  if (FS.exists(name)) {
    Log_info("file %s exists", name);
    File file = FS.open(name, FILE_READ);
    if (file) {
      return file.readBytes((char *)out_buffer, size) == size;
    } else {
      Log_error("File %s open error", name);
      return false;
    }
  } else {
    Log_info("file %s doesn\'t exists", name);
    return false;
  }
}

/**
 * @brief Function to delete old versions of plugin images (by comparing the timestamp)
 *        It also deletes files that are older than 24h to keep SPIFFS from filling up
 * @param name filename
 * @return nothing
 */
void filesystem_purge_old_file(const char *name) {
  uint32_t timestamp;
  time_t now;
  File rootDir;
  char szTemp[IMAGE_PATH_SIZE];
  bool bDel;

  time(&now); // get the current epoch time
  rootDir = FS.open("/");
  while (File file = rootDir.openNextFile()) {
    Log_info("Checking file \"%s\" for deletion", file.name());

    if (file.isDirectory()) {
      Log_info("Skipping directory \"%s\"", file.name());
      file.close();
      continue;
    }

    const char *s = file.name();

    timestamp = filesystem_extract_timestamp(s);
    bDel = false;

    if (strlen(s) + 2 > sizeof(szTemp)) continue;
    snprintf(szTemp, sizeof(szTemp), "/%s", s);
#ifdef PARALLEL_EPD
    if (image_cache::protect(szTemp, DisplayedImage::get(), name)) continue;
    // Bound the hash cache even without NTP. Only prune known cache files.
    if (image_cache::isHashedPng(szTemp)) {
      file.close();
      FS.remove(szTemp);
      continue;
    }
    if (!timestamp) continue;
#endif

    Log_info("Comparing name %s with %s, timestamp %" PRIu32 ", current time %" PRIu32, name, file.name(), timestamp,
             (uint32_t)now);
    if (strncmp(name, szTemp, 14) == 0) { // older version of the same file
      Log_info("Deleting older version of plugin image %s - %s", name, file.name());
      bDel = true;
    } else if ((uint32_t)now > timestamp + 60 * 60 * 24) { // More than 24h old, or no timestamp
      Log_info("Deleting image older than 24h - %s", file.name());
      bDel = true;
    }
    if (bDel) { // to avoid double code
      Log_info("Deleting file %s", szTemp);
      file.close();
      FS.remove(szTemp);
    }
  }
  rootDir.close();

} /* filesystem_purge_old_file() */

/**
 * @brief Function to write data to file
 * @param name filename
 * @param in_buffer pointer to input buffer
 * @param size size of the input buffer
 * @return size of written bytes
 */
size_t filesystem_write_to_file(const char *name, uint8_t *in_buffer, size_t size) {
#ifdef PARALLEL_EPD
  return image_cache::replace(FS, name, in_buffer, size) ? size : 0;
#else
  uint32_t FS_freeBytes = (FS.totalBytes() - FS.usedBytes());
  Log_info("FS free space - %" PRIu32 ", total -%zu", FS_freeBytes, FS.totalBytes());
  if (FS.exists(name)) {
    Log_info("file %s exists. Deleting...", name);
    if (FS.remove(name))
      Log_info("file %s deleted", name);
    else
      Log_info("file %s deleting failed", name);
  } else {
    Log_info("file %s doesn't exist.", name);
  }
//    delay(100);
  File file = FS.open(name, FILE_WRITE, true);
  if (file) {
        // Write the buffer in chunks
    size_t bytesWritten = 0;
    while (bytesWritten < size) {

      size_t diff = size - bytesWritten;
      size_t chunkSize = _min(4096, diff);
      uint16_t res = file.write(in_buffer + bytesWritten, chunkSize);
      if (res != chunkSize) {
        file.close();

        Log_info("Erasing FS...");
        if (FS.format()) {
          Log_info("FS erased successfully.");
        } else {
          Log_error("Error erasing FS.");
        }

        return bytesWritten;
      }
      bytesWritten += chunkSize;
    }
    Log_info("file %s writing success - %d bytes", name, bytesWritten);
    file.close();
    return bytesWritten;
  } else {
    Log_error("File open ERROR");
    return 0;
  }
#endif
}

/**
 * @brief Function to check if file exists
 * @param name filename
 * @return result - true if exists; false - if not exists
 */
bool filesystem_file_exists(const char *name) {
  if (FS.exists(name)) {
    Log_info("file %s exists.", name);
    return true;
  } else {
    Log_info("file %s does not exist.", name);
    return false;
  }
}

/**
 * @brief Function to delete the file
 * @param name filename
 * @return result - true if success; false - if failed
 */
bool filesystem_file_delete(const char *name) {
  if (FS.exists(name)) {
    if (FS.remove(name)) {
      Log_info("file %s deleted", name);
      return true;
    } else {
      Log_error("file %s deleting failed", name);
      return false;
    }
  } else {
    Log_info("file %s doesn't exist", name);
    return true;
  }
}

/**
 * @brief Function to rename the file
 * @param old_name old filename
 * @param new_name new filename
 * @return result - true if success; false - if failed
 */
bool filesystem_file_rename(const char *old_name, const char *new_name) {
  if (FS.exists(old_name)) {
    Log_info("file %s exists.", old_name);
    bool res = FS.rename(old_name, new_name);
    if (res) {
      Log_info("file %s renamed to %s.", old_name, new_name);
      return true;
    } else
      Log_error("file %s wasn't renamed.", old_name);
    return false;
  } else {
    Log_info("file %s not exists.", old_name);
    return false;
  }
}

void list_files() {
  Log_info("Filesystem Usage: %d/%d", FS.usedBytes(), FS.totalBytes());
  File rootDir = FS.open("/");

  while (File file = rootDir.openNextFile()) {
    Log_info("  %d  %s", file.size(), file.name());
  }
  rootDir.close();
}

uint32_t filesystem_extract_timestamp(const char *filename) {
  if (strlen(filename) < 10) {
    return 0;
  }

  const char *szTimestamp = &filename[strlen(filename) - 10];
  bool is_numeric = true;

  for (int i = 0; i < 10 && is_numeric; i++) {
    is_numeric = (szTimestamp[i] >= '0' && szTimestamp[i] <= '9');
  }

  if (is_numeric) {
    return (uint32_t)atoi(szTimestamp);
  } else {
    return 0;
  }
}

bool writeImageToFile(const char *name, uint8_t *in_buffer, size_t size, bool purge_old) {
  if (size > FS.totalBytes()) {
    Log_info("Not caching %s: %zu bytes, the filesystem holds %zu", name, size, FS.totalBytes());
    return false;
  }
  if (purge_old) filesystem_purge_old_file(name);
  size_t res = filesystem_write_to_file(name, in_buffer, size);
  if (res != size) {
    Log_error_submit("Image cache write failed: %s (%zu of %zu bytes)", name, res, size);
    return false;
  }
  Log_info("file %s writing success - %zu bytes", name, res);
  return true;
}

void update_playlist_order(Preferences &preferences, const char *new_path, const char *prev_path) {
  String order = preferences.getString(PREFERENCES_PLAYLIST_ORDER_KEY, "");
  String newStr = String(new_path);
  // Content addresses identify complete files. Only plugin names have versions sharing a prefix.
  String prefix = image_hash::isPath(new_path) ? newStr : newStr.substring(0, 14);
  String prevStr = String(prev_path);

  if (order.isEmpty()) {
    preferences.putString(PREFERENCES_PLAYLIST_ORDER_KEY, newStr);
    return;
  }

  // Scan list: update in-place if prefix matches (refresh), otherwise build a cleaned list
  // dropping entries whose files no longer exist (except prev_path, which anchors insertion).
  bool found = false;
  String result = "";
  int start = 0;
  while (start <= (int)order.length()) {
    int sep = order.indexOf('|', start);
    String entry = (sep < 0) ? order.substring(start) : order.substring(start, sep);
    if (!entry.isEmpty()) {
      if (!found && entry.startsWith(prefix)) {
        result += (result.isEmpty() ? "" : "|") + newStr;
        found = true;
      } else if (entry == prevStr || filesystem_file_exists(entry.c_str())) {
        result += (result.isEmpty() ? "" : "|") + entry;
      }
      // else: file was purged from filesystem — drop from list
    }
    if (sep < 0) break;
    start = sep + 1;
  }
  if (found) {
    preferences.putString(PREFERENCES_PLAYLIST_ORDER_KEY, result);
    return;
  }

  // New plugin — insert right after prev_path's position in the cleaned list
  String result2 = "";
  bool inserted = false;
  start = 0;
  while (start <= (int)result.length()) {
    int sep = result.indexOf('|', start);
    String entry = (sep < 0) ? result.substring(start) : result.substring(start, sep);
    if (!entry.isEmpty()) {
      result2 += (result2.isEmpty() ? "" : "|") + entry;
      if (!inserted && entry == prevStr) {
        result2 += "|" + newStr;
        inserted = true;
      }
    }
    if (sep < 0) break;
    start = sep + 1;
  }
  if (!inserted) result2 += (result2.isEmpty() ? "" : "|") + newStr;
  preferences.putString(PREFERENCES_PLAYLIST_ORDER_KEY, result2);
}

#ifdef PARALLEL_EPD
bool filesystem_verify_image(const char *path, const uint8_t *data, size_t size) {
  if (image_hash::verify(path, data, size, mbedtls_sha256)) return true;
  Log_error("PNG SHA-256 verification failed");
  return false;
}
#endif

void filesystem_fix_filename(const char *src, char (&dest)[IMAGE_PATH_SIZE]) {
#ifdef PARALLEL_EPD
  if (image_hash::makePath(src, dest)) return;
#endif
  int iLen;

  // SPIFFS only allows 32 bytes for the name, so if it's too long, fix it
  dest[0] = '/'; // SPIFFS requires files to start with the root dir
  iLen = strlen(src);
  if (iLen > 31) {
    memcpy(&dest[1], src, 7);          // first 7 chars are "plugin-" or "mashup-"
    strcpy(&dest[8],
           &src[iLen - 17]); // get the prefix name and unique id plus timestamp (e.g. mashup-066cc3-1771674964)
  } else {
    memcpy(&dest[1], src, iLen + 1); // include the terminator for 31-character names
  }
} /* filesystem_fix_filename() */

bool filesystem_fixed_file_exists(String &newName) {
  char szTemp[IMAGE_PATH_SIZE];

  filesystem_fix_filename(
    newName.c_str(),
    szTemp); // shorten the name (if needed) to fit the SPIFFS file length limit of 31 chars + 0 terminator
  return filesystem_file_exists(szTemp);
} /* filesystem_fixed_file_exists() */

/**
 * @brief Function to read an image from the file system
 * @param filename
 * @param pointer to file size returned
 * @return pointer to allocated buffer
 */
uint8_t *display_read_file(const char *filename, int *file_size) {
  uint8_t *buffer = nullptr;
  *file_size = filesystem_read_and_allocate(filename, &buffer);
  return buffer;
} /* display_read_file() */
