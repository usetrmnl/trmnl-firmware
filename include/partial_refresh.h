#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace PartialRefresh {
  enum class Action { Full, Clean, Partial, Skip };
  constexpr uint8_t MAX_PARTIALS = 7;
  constexpr uint8_t MAX_VERIFIED_PARTIALS = 2;
#ifndef TRMNL_PARTIAL_PERCENT
#define TRMNL_PARTIAL_PERCENT 10
#endif
  static_assert(TRMNL_PARTIAL_PERCENT > 0 && TRMNL_PARTIAL_PERCENT <= 15,
                "Use a partial refresh limit between 1 and 15 percent");

  // FastEPD packs two bytes per iteration and defaults to a last row of 4095.
  inline bool supportsGeometry(uint32_t width, uint32_t height) {
    return width && width % 16 == 0 && height && height <= 4096;
  }

  // Only compare exact, unrotated grayscale PNGs. The current file has already been decoded.
  // The cached one must also pass the decoder before any previous pixels can be used.
  inline bool nativeMono(const uint8_t *data, size_t size, uint32_t width, uint32_t height) {
    static const uint8_t header[] = {137, 'P', 'N', 'G', 13, 10, 26, 10, 0, 0, 0, 13, 'I', 'H', 'D', 'R'};
    if (!data || size < 33 || memcmp(data, header, sizeof(header)) != 0) return false;
    for (int i = 0; i < 4; i++) {
      if (data[16 + i] != uint8_t(width >> (24 - 8 * i)) || data[20 + i] != uint8_t(height >> (24 - 8 * i)))
        return false;
    }
    return data[24] == 1 && data[25] == 0 && data[26] == 0 && data[27] == 0 && data[28] == 0;
  }

  struct History {
    uint32_t checksum; // encoded bytes of the last acknowledged frame, checked before re-decoding
    uint8_t partials;
    bool valid;

    bool canRestore(bool visible, bool timerWake, bool interactive) const {
      return valid && visible && timerWake && !interactive;
    }

    void commit(Action action, uint32_t crc) {
      checksum = crc;
      valid = true;
      if (action == Action::Partial)
        ++partials;
      else if (action != Action::Skip)
        partials = 0;
    }
  };

  struct Decision {
    Action action;
    size_t changed;
    size_t erased;
  };

  // A replacement paragraph can erase almost every old letter while changing
  // very little of the whole screen. Limit black-to-white transitions separately.
  inline Decision compareVerified(const uint8_t *previous, const uint8_t *current, size_t bytes, uint8_t partials) {
    if (!previous || !current || previous == current || !bytes || bytes > SIZE_MAX / 8) return {Action::Clean, 0, 0};
    size_t changed = 0, erased = 0;
    for (size_t i = 0; i < bytes; ++i) {
      const uint8_t next = current[i];
      const uint8_t diff = previous[i] ^ next;
      if (!diff) continue;
      changed += __builtin_popcount(diff);
      erased += __builtin_popcount(diff & next); // FastEPD uses 1 for white
    }
    if (!changed) return {Action::Skip, 0, 0};
    // Strictly below 1% changed and 0.5% erased, without multiplying large counts.
    const size_t pixels = bytes * 8;
    const bool small = changed <= (pixels - 1) / 100 && erased <= (pixels - 1) / 200;
    return {small && partials < MAX_VERIFIED_PARTIALS ? Action::Partial : Action::Clean, changed, erased};
  }

  // Both frames must be packed one-bit pixels with the same geometry and no line padding.
  inline Action compare(const uint8_t *previous, const uint8_t *current, size_t bytes, uint8_t partials) {
    if (!previous || !current || !bytes || previous == current || bytes > SIZE_MAX / 8) return Action::Full;
    const size_t pixels = bytes * 8;
    const size_t limit = pixels / 100 * TRMNL_PARTIAL_PERCENT + pixels % 100 * TRMNL_PARTIAL_PERCENT / 100;
    size_t changed = 0;
    for (size_t i = 0; i < bytes; ++i) {
      const uint8_t diff = previous[i] ^ current[i];
      if (!diff) continue;
      if (partials >= MAX_PARTIALS) return Action::Clean;
      changed += __builtin_popcount(diff);
      if (changed > limit) return Action::Full;
    }
    return changed ? Action::Partial : Action::Skip;
  }
} // namespace PartialRefresh
