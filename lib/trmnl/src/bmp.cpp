#include <algorithm>
#include <bmp.h>
#include <inttypes.h>
#include <trmnl_log.h>

/**
 * @brief Function to parse .bmp file header
 * @param data pointer to the buffer
 * @param size number of bytes available in the buffer
 * @param reversed variable address to store parsed color schematic
 * @return bmp_err_e error code
 */
bmp_err_e parseBMPHeader(uint8_t *data, uint32_t size, bool &reversed) {

  // This decoder consumes a 62-byte header and an uncompressed 800 x 480 bitmap.
  if (!data || size < 48062) return BMP_BAD_SIZE;
  // Check if the file is a BMP image
  if (data[0] != 'B' || data[1] != 'M') {
    Log_fatal("It is not a BMP file");
    return BMP_NOT_BMP;
  }
  // Get width and height from the header
  uint32_t width = *(uint32_t *)&data[18];
  uint32_t height = *(uint32_t *)&data[22];
  uint16_t bitsPerPixel = *(uint16_t *)&data[28];
  uint32_t compressionMethod = *(uint32_t *)&data[30];
  uint32_t imageDataSize = *(uint32_t *)&data[34];
  uint32_t colorTableEntries = *(uint32_t *)&data[46];

  if (bitsPerPixel != 1 || compressionMethod != 0) return BMP_BAD_SIZE;
  if (colorTableEntries == 0) colorTableEntries = 2;

  if (width != 800 || height != 480 || imageDataSize != 48000 || colorTableEntries != 2) return BMP_BAD_SIZE;
  // Get the offset of the pixel data
  uint32_t dataOffset = *(uint32_t *)&data[10];

  // Display BMP information
  Log_info("BMP Header Information:\r\nWidth: %" PRIu32 "\r\nHeight: %" PRIu32
           "\r\nBits per Pixel: %u\r\nCompression Method: "
           "%" PRIu32 "\r\nImage Data Size: %" PRIu32 "\r\nColor Table Entries: %" PRIu32 "\r\nData offset: %" PRIu32,
           width, height, bitsPerPixel, compressionMethod, imageDataSize, colorTableEntries, dataOffset);

  // Check if there's a color table
  if (dataOffset == 62) {
    // Read color table entries
    uint32_t colorTableSize = colorTableEntries * 4; // Each color entry is 4 bytes

    // Display color table
    Log_info("Color table");
    for (uint32_t i = 0; i < colorTableSize; i += 4) {
      Log_info("Color %" PRIu32 ": B-%d, R-%d, G-%d, A-%d", i / 4 + 1, data[54 + i], data[55 + i], data[56 + i],
               data[57 + i]);
    }

    if (data[54] == 0 && data[55] == 0 && data[56] == 0 && data[57] == 0 && data[58] == 255 && data[59] == 255 &&
        data[60] == 255 && data[61] == 0) {
      Log_info("Color scheme standart");
      reversed = false;
    } else if (data[54] == 255 && data[55] == 255 && data[56] == 255 && data[57] == 0 && data[58] == 0 &&
               data[59] == 0 && data[60] == 0 && data[61] == 0) {
      Log_info("Color scheme reversed");
      reversed = true;
    } else {
      Log_info("Color scheme demaged");
      return BMP_COLOR_SCHEME_FAILED;
    }
    return BMP_NO_ERR;
  } else {
    return BMP_INVALID_OFFSET;
  }
}

bool bmpIsPaletteReversed(const uint8_t *data) {
  // Color table starts at offset 54; entries are B, G, R, A
  const uint8_t *c0 = &data[54];
  const uint8_t *c1 = &data[58];
  uint32_t gray0 = c0[0] + (c0[1] << 1) + c0[2];
  uint32_t gray1 = c1[0] + (c1[1] << 1) + c1[2];
  return gray0 > gray1;
}

void bmpNormalizePolarity(const uint8_t *data, uint8_t *pixels, uint32_t pixelBytes) {
  if (data[0] != 'B' || data[1] != 'M' || !bmpIsPaletteReversed(data)) return;
  for (uint32_t i = 0; i < pixelBytes; i++) {
    pixels[i] = ~pixels[i];
  }
}

bool bmpSwapPixelLayout(uint8_t *data, uint32_t size) {
  if (!data || size < 62 || data[0] != 'B' || data[1] != 'M') return false;
  const uint32_t width = data[18] | (data[19] << 8);
  const uint32_t height = data[22] | (data[23] << 8);
  const uint32_t stride = width / 8;
  if (!stride || !height || stride * height > size - 62) return false;

  uint8_t *pixels = data + 62;
  bmpNormalizePolarity(data, pixels, stride * height);
  for (uint32_t y = 0; y < height / 2; ++y) {
    uint8_t *row = pixels + y * stride;
    std::swap_ranges(row, row + stride, pixels + (height - 1 - y) * stride);
  }
  return true;
}
