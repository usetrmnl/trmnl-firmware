#include "displayed_image.h"

#include <filesystem.h>
#include <string.h>

#include "esp_attr.h"

namespace DisplayedImage {
  // Cache path of the image currently on the display
  RTC_DATA_ATTR static char szPrevFile[IMAGE_PATH_SIZE] = {0};
  RTC_DATA_ATTR static bool covered = false;

  // Callers pass the canonical path returned by filesystem_fix_filename.
  void remember(const char *filename) {
    strncpy(szPrevFile, filename, sizeof(szPrevFile) - 1);
    szPrevFile[sizeof(szPrevFile) - 1] = '\0';
    covered = false;
  }

  void cover() { covered = true; }

  bool exists() { return !covered && szPrevFile[0] != '\0'; }

  bool matches(const char *filename) { return !covered && strcmp(szPrevFile, filename) == 0; }

  char *get() { return szPrevFile; }
} // namespace DisplayedImage
