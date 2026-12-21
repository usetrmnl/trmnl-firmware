#pragma once

// A failed decode leaves the panel alone. A failed refresh leaves its contents unknown.
enum class ImageDrawResult { Shown, InvalidImage, NoMemory, PanelFailed };

// Decoder functions return nonnegative panel modes, or a negative error.
constexpr int IMAGE_DECODE_NO_MEMORY = -2;

inline ImageDrawResult decodeFailure(int rc) {
  return rc == IMAGE_DECODE_NO_MEMORY ? ImageDrawResult::NoMemory : ImageDrawResult::InvalidImage;
}
