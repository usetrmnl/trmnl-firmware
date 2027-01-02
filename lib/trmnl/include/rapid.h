#pragma once

#include <stdint.h>

namespace Rapid {
  struct Planes {
    uint8_t first;
    uint8_t second;
  };

  // The UC8179 uses the two RAM bits as a waveform index. Map both unchanged
  // colors to WW (idle), freeing BB for the second half of the erase checkerboard.
  inline Planes encode(uint8_t before, uint8_t after, int y) {
    const uint8_t erase = ~before & after;
    const uint8_t draw = before & ~after;
    const uint8_t odd = (y & 1) ? 0xaa : 0x55; // leftmost pixel is the high bit
    return {uint8_t(~erase), uint8_t(~(draw | (erase & odd)))};
  }

  struct Phase {
    uint8_t drive;
    uint8_t frames[4];
    uint8_t repeats;
  };

  struct Waveform {
    Phase phases[7];

    Waveform(uint8_t initial, uint8_t cleanup) {
      phases[0] = {initial, {24, 0, 0, 0}, 1};
      // Each pair of neighbors gets one white pulse apiece, one frame apart.
      constexpr uint8_t gaps[] = {2, 3, 4, 5, 6, 8};
      for (int i = 0; i < 6; ++i)
        phases[i + 1] = {cleanup, {gaps[i], 1, 1, 1}, 1};
    }
  };
  static_assert(sizeof(Waveform) == 42, "UC8179 LUT length");
} // namespace Rapid
