#pragma once

#include <stdint.h>

namespace Rapid {
  void invalidate();
  void remember(const uint8_t *image, int size);
  enum class Result { Skip, Done, Failed };
  Result refresh(uint8_t *image, int size);
} // namespace Rapid
