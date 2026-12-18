#pragma once

#include <stdint.h>
#include <string.h>

namespace image_cache {
  // LittleFS rename can atomically replace an existing file.
  // Keep the staging name outside the public image namespace.
  constexpr const char *pending = "/system/.image-pending";

  template <class Filesystem> bool replace(Filesystem &fs, const char *name, const uint8_t *data, size_t size) {
    if (!size || !data || !name || name[0] != '/' || !name[1] || strchr(name + 1, '/')) return false;
    auto dest = fs.open(pending, "w", true);
    if (!dest) return false;
    size_t written = 0;
    while (written < size) {
      const size_t chunk = size - written > 4096 ? 4096 : size - written;
      if (dest.write(data + written, chunk) != chunk) break;
      written += chunk;
    }
    dest.close();
    // A buffered write may fail only at close. Reopen and verify before publishing.
    bool valid = written == size;
    if (valid) {
      auto check = fs.open(pending, "r");
      valid = check && check.size() == size;
      uint8_t block[512];
      for (size_t pos = 0; valid && pos < size; pos += sizeof(block)) {
        const size_t count = size - pos > sizeof(block) ? sizeof(block) : size - pos;
        valid = check.read(block, count) == count && !memcmp(block, data + pos, count);
      }
      check.close();
    }
    if (valid && fs.rename(pending, name)) return true;
    fs.remove(pending);
    return false;
  }
} // namespace image_cache
