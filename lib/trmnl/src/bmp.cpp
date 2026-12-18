#include <bmp.h>
#include <inttypes.h>
#include <string.h>
#include <trmnl_log.h>

// BMP header fields are not aligned; a cast-and-dereference load there is undefined behavior
template <typename T> static T readUnaligned(const uint8_t *source) {
  T value;
  memcpy(&value, source, sizeof(T));
  return value;
}

/**
 * @brief Function to parse .bmp file header
 * @param data pointer to the buffer
 * @param reserved variable address to store parsed color schematic
 * @return bmp_err_e error code
 */
bmp_err_e parseBMPHeader(uint8_t *data, bool &reversed) {

  // Check if the file is a BMP image
  if (data[0] != 'B' || data[1] != 'M') {
    Log_fatal("It is not a BMP file");
    return BMP_NOT_BMP;
  }
  // Get width and height from the header
  uint32_t width = readUnaligned<uint32_t>(data + 18);
  uint32_t height = readUnaligned<uint32_t>(data + 22);
  uint16_t bitsPerPixel = readUnaligned<uint16_t>(data + 28);
  uint32_t compressionMethod = readUnaligned<uint32_t>(data + 30);
  uint32_t imageDataSize = readUnaligned<uint32_t>(data + 34);
  uint32_t colorTableEntries = readUnaligned<uint32_t>(data + 46);

  if (colorTableEntries == 0) colorTableEntries = (1 << bitsPerPixel);

  if (width != 800 || height != 480 || bitsPerPixel != 1 || imageDataSize != 48000 || colorTableEntries != 2)
    return BMP_BAD_SIZE;
  // Get the offset of the pixel data
  uint32_t dataOffset = readUnaligned<uint32_t>(data + 10);

  // Display BMP information
  Log_info("BMP Header Information:\r\nWidth: %" PRIu32 "\r\nHeight: %" PRIu32
           "\r\nBits per Pixel: %u\r\nCompression Method: "
           "%" PRIu32 "\r\nImage Data Size: %" PRIu32 "\r\nColor Table Entries: %" PRIu32 "\r\nData offset: %" PRIu32,
           width, height, bitsPerPixel, compressionMethod, imageDataSize, colorTableEntries, dataOffset);

  // Check if there's a color table
  if (dataOffset > 54) {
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
