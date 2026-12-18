#pragma once

#include <image_hash.h>
#include <stdint.h>
#include <string.h>

namespace image_cache {
  // Prune both full SHA-256 keys and the old shortened hash names.
  inline bool isHashedPng(const char *path) {
    if (image_hash::isPath(path)) return true;
    return strlen(path) == 25 && path[0] == '/' && strspn(path + 1, "0123456789abcdefABCDEF") == 20 &&
           !strcmp(path + 21, ".png");
  }

  inline bool protect(const char *path, const char *current, const char *candidate) {
    return !strcmp(path, current) || !strcmp(path, candidate) || !strcmp(path, "/logo.png") ||
           !strcmp(path, "/logo.bmp") || !strcmp(path, "/current.bmp") || !strcmp(path, "/last.bmp");
  }
} // namespace image_cache
