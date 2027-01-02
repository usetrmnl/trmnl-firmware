#if defined(BOARD_TRMNL) && defined(TRMNL_RAPID)
#include "rapid_refresh.h"

#include <PNGdec.h>
#include <display_internal.h>
#include <epd_panel_rev.h>
#include <esp_crc.h>
#include <filesystem.h>
#include <globals.h>
#include <memory>
#include <rapid.h>
#include <trmnl_log.h>

#include "displayed_image.h"

namespace Rapid {
  // The cache path can be reused or a write can fail. Check the actual bytes
  // against the last completed draw before using the file as panel history.
  RTC_DATA_ATTR static uint32_t last_crc = 0;

  void invalidate() { last_crc = 0; }

  constexpr int pitch = 800 / 8;
  struct Frame {
    uint8_t pixels[480][pitch];
    int rows;
    bool compare;
  };

  static int decode_row(PNGDRAW *line) {
    Frame &frame = *static_cast<Frame *>(line->pUser);
    if (line->y != frame.rows || line->y >= 480 || line->iWidth != 800) return 0;
    uint8_t *row = frame.pixels[frame.rows++];
    uint8_t invert = 0;
    if (line->iPixelType == PNG_PIXEL_INDEXED) {
      const uint8_t *p = line->pPalette;
      if (p[0] + 4 * p[1] + p[2] > p[3] + 4 * p[4] + p[5]) invert = 0xff;
    }
    uint8_t first[pitch];
    for (int x = 0; x < pitch; ++x) {
      uint8_t pixel = line->pPixels[x] ^ invert;
      if (frame.compare) {
        auto planes = encode(row[x], pixel, line->y);
        first[x] = planes.first;
        row[x] = planes.second;
      } else {
        row[x] = pixel;
      }
    }
    if (frame.compare) bbep.writeData(first, pitch);
    return 1;
  }

  static bool decode(PNG &png, Frame &frame, uint8_t *data, int size, bool compare) {
    if (png.openRAM(data, size, decode_row) != PNG_SUCCESS) return false;
    frame.rows = 0;
    frame.compare = compare;
    bool ok = png.getBpp() == 1 && png.getWidth() == 800 && png.getHeight() == 480 &&
              png.decode(&frame, PNG_CHECK_CRC) == PNG_SUCCESS && frame.rows == 480;
    png.close();
    return ok;
  }

  static bool write_planes(uint8_t *image, int size, uint32_t previous) {
    uint8_t *data = nullptr;
    size_t length = filesystem_read_and_allocate(DisplayedImage::get(), &data);
    std::unique_ptr<uint8_t, decltype(&free)> cached(data, free);
    if (!length || esp_crc32_le(0, data, length) != previous) return false;

    std::unique_ptr<PNG> png(new (std::nothrow) PNG());
    std::unique_ptr<Frame> frame(new (std::nothrow) Frame);
    if (!png || !frame || !decode(*png, *frame, data, length, false)) return false;
    cached.reset();

    // Reuse each old row for plane 2 as soon as plane 1 has been sent.
    // Plane 2 still holds the stock image until the entire decode succeeds.
    // The selectors cannot serve as the old image for a stock partial.
    bCanDoPartial = false;
    bbep.writeCmd(UC8151_DTM1);
    if (!decode(*png, *frame, image, size, true)) return false;
    bbep.writeCmd(UC8151_DTM2);
    for (auto &row : frame->pixels)
      bbep.writeData(row, pitch);
    return true;
  }

  static bool wait_idle(unsigned timeout) {
    uint32_t start = millis();
    while (bbep.isBusy()) {
      if (millis() - start >= timeout) return false;
    }
    return true;
  }

  static bool drive() {
    bbep.sendInit(REFRESH_PARTIAL);
    bool ok = !bbep.isBusy();
    if (ok) {
      // VCOM, WW, BW, WB, BB, border. A drive byte has four 2-bit slots.
      Waveform tables[] = {{0, 0}, {0, 0}, {0x80, 0x20}, {0x40, 0}, {0x80, 0x08}, {0, 0}};
      uint8_t command = UC8151_LUT_VCOM;
      for (auto &table : tables) {
        bbep.writeCmd(command++);
        bbep.writeData(reinterpret_cast<uint8_t *>(&table), sizeof(table));
      }
      bbep.writeCmd2(UC8151_DRF, 0);
      ok = bbep.isBusy() && wait_idle(6000);
    }
    bbep.writeCmd(UC8151_POFF);
    return wait_idle(1000) && ok;
  }

  static bool supported(const uint8_t *image, int size) {
    // Full-size, non-interlaced, one-bit grayscale or indexed PNG.
    return bbep.getPanelType() == EP75_800x480 && size >= 33 && !memcmp(image, "\x89PNG\r\n\x1a\n", 8) &&
           MOTOLONG(&image[16]) == 800 && MOTOLONG(&image[20]) == 480 && image[24] == 1 &&
           (image[25] == PNG_PIXEL_GRAYSCALE || image[25] == PNG_PIXEL_INDEXED) && image[28] == 0;
  }

  void remember(const uint8_t *image, int size) {
    last_crc = supported(image, size) ? esp_crc32_le(0, image, size) : 0;
  }

  Result refresh(uint8_t *image, int size) {
    if (!last_crc || !rapid_temperature_ok() || !DisplayedImage::exists() || !supported(image, size))
      return Result::Skip;

    const uint32_t previous = last_crc;
    invalidate();
    if (!write_planes(image, size, previous)) return Result::Skip;
    Log_info("Rapid refresh");
    return drive() ? Result::Done : Result::Failed;
  }
} // namespace Rapid
#endif
