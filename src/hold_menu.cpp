#include <board_config.h>
#include <config.h>
#include <display_internal.h>
#include <display_widgets.h>
#include <globals.h>
#include <hold_menu.h>
#include <initializer_list>
#include <trmnl_log.h>

#include "displayed_image.h"
#include "fonts.h"

#ifdef BB_EPAPER
// Two concentric borders: 1 px, a 2 px gap, 2 px
#define HOLD_BOX_OUTER   1
#define HOLD_BOX_GAP     2
#define HOLD_BOX_INNER   2
#define HOLD_BOX_BORDER  (HOLD_BOX_OUTER + HOLD_BOX_GAP + HOLD_BOX_INNER)
#define HOLD_BOX_MARGIN  8  // white round the box, so it shows on any image
#define HOLD_BOX_PADDING 32 // from the border to what's inside
// A rail across the top: a stop for each item, joined by tubes, with the item's name below it
#define HOLD_STOP_SIZE   26 // diameter
#define HOLD_STOP_BORDER 3
#define HOLD_TUBE_W      108 // between two stops: divisible by the steps it fills in (3 and 9)
#define HOLD_TUBE_H      12
#define HOLD_TUBE_BORDER 2
#define HOLD_ITEM_STEP   (HOLD_STOP_SIZE + HOLD_TUBE_W)
#define HOLD_ITEM_GAP    14 // from the rail to the items' names
#define HOLD_LINE_GAP    10 // from "Reset" to the text added below it
#define HOLD_HELP_GAP    40 // from the items' names to the text at the bottom

// The rail rests on an item, then fills toward the next one
#define HOLD_DWELL_TIME  2000 // ms it rests
#define HOLD_STEP_TIME   1000 // ms per step it fills, the last of them as the next item is reached

// What the menu shows: the item its rail has reached, and step/steps of the tube to the next one filled
struct HoldMenuState {
  int item, step, steps;
  bool operator==(const HoldMenuState &other) const { return item == other.item && step == other.step; }
};

static bool hold_box_active = false;
static HoldMenuState hold_shown; // while hold_box_active

static HoldMenuState hold_menu_state(unsigned long held) {
  if (held >= BUTTON_SOFT_RESET_TIME) return {2, 0, 1};
  const bool settings = held >= BUTTON_HOLD_TIME;
  const unsigned long fill_from = (settings ? BUTTON_HOLD_TIME : BUTTON_MEDIUM_HOLD_TIME) + HOLD_DWELL_TIME;
  const unsigned long to = settings ? BUTTON_SOFT_RESET_TIME : BUTTON_HOLD_TIME;
  const int step = held < fill_from ? 0 : (held - fill_from) / HOLD_STEP_TIME + 1;
  return {settings ? 1 : 0, step, (int)((to - fill_from) / HOLD_STEP_TIME) + 1};
}

// Which pixels of the window a refresh drives
enum HoldRefresh { HOLD_DRIVE_ALL, HOLD_DRIVE_CHANGED };

// Loads the box's own refresh waveform. bb_epaper's partial refresh drives the pixels turning white and
// then those turning black, 30 frames each (about 1.3 s in all), so the rail couldn't keep up with its
// one step a second. This drives both at once, in about 0.6 s.
static void load_hold_waveform(HoldRefresh refresh) {
  const uint8_t FRAMES = 30; // at 50 Hz, as many as bb_epaper gives each color
  const uint8_t NONE = 0x00, TO_BLACK = 0x40, TO_WHITE = 0x80;
  const bool all = refresh == HOLD_DRIVE_ALL;
  const struct {
    uint8_t cmd, drive;
  } luts[] = {
      {UC8151_LUT_VCOM, NONE},   {UC8151_LUT_WW, all ? TO_WHITE : NONE}, {UC8151_LUT_BW, TO_WHITE},
      {UC8151_LUT_WB, TO_BLACK}, {UC8151_LUT_BB, all ? TO_BLACK : NONE}, {UC8151_LUT_VCOM2, NONE},
  };
  for (const auto &lut : luts) {
    uint8_t rows[42] = {lut.drive, FRAMES, 1, 0, 0, 1}; // one row: the drive, then a frame to discharge
    bbep.writeCmd(lut.cmd);
    bbep.writeData(rows, sizeof(rows));
  }
}

static void hold_panel_cmd(uint8_t cmd, std::initializer_list<uint8_t> args) {
  uint8_t data[8];
  int n = 0;
  for (uint8_t arg : args)
    data[n++] = arg;
  bbep.writeCmd(cmd);
  if (n) bbep.writeData(data, n);
}

// Powers the panel up as bb_epaper's 1-bit partial refresh does (epd75_init_sequence_partial), for
// every temperature profile. It stays on from step to step.
static void start_hold_panel(void) {
  hold_panel_cmd(UC8151_PWR, {0x07, 0x07, 0x3f, 0x3f});
  hold_panel_cmd(0x82, {0x1e}); // VCOM DC
  hold_panel_cmd(UC8151_PON, {});
  bbep.wait();
  hold_panel_cmd(UC8151_PSR, {0x3f}); // 1-bit, waveform from the registers
  hold_panel_cmd(UC8151_TRES, {0x03, 0x20, 0x01, 0xe0});
  hold_panel_cmd(0x15, {0x00});
  hold_panel_cmd(UC8151_CDI, {0x29, 0x07}); // the new image becomes the old one after a refresh
  hold_panel_cmd(UC8151_TCON, {0x22});
}

static bool begin_hold_box(void) {
  if (hold_box_active) return true;
  // The commands and waveform are for the OG's 7.5" black and white panel, which other boards use too
  if (pDevice->panel_set != EPD_75) return false;
  display_init();
  display_prepare_message();
  start_hold_panel();
  hold_box_active = true;
  DisplayedImage::cover(); // so the image under the box is redrawn even if the server sends the same one
  return true;
}

// The rail's stop for an item, black once the item is reached
static void draw_hold_stop(int x, int y, bool reached) {
  display_fill_pill(x, y, HOLD_STOP_SIZE, HOLD_STOP_SIZE, BBEP_BLACK);
  if (reached) return;
  const int inside = HOLD_STOP_SIZE - 2 * HOLD_STOP_BORDER;
  display_fill_pill(x + HOLD_STOP_BORDER, y + HOLD_STOP_BORDER, inside, inside, BBEP_WHITE);
}

// The rail's tube after the stop at (stop_x, y), step/steps of it filled from the left. It runs on behind both stops,
// so draw those after it.
static void draw_hold_tube(int stop_x, int y, int step, int steps) {
  const int top = y + (HOLD_STOP_SIZE - HOLD_TUBE_H) / 2;
  bbep.fillRect(stop_x + HOLD_STOP_SIZE / 2, top, HOLD_ITEM_STEP, HOLD_TUBE_H, BBEP_BLACK);
  const int filled_to = stop_x + HOLD_STOP_SIZE + HOLD_TUBE_W * step / steps;
  const int end = stop_x + HOLD_ITEM_STEP + HOLD_STOP_SIZE / 2;
  if (step < steps) {
    bbep.fillRect(filled_to, top + HOLD_TUBE_BORDER, end - filled_to, HOLD_TUBE_H - 2 * HOLD_TUBE_BORDER, BBEP_WHITE);
  }
}

// Text centered on center_x
static void draw_hold_text(const char *text, int center_x, int baseline) {
  BB_RECT r;
  bbep.setCursor(0, 0);
  bbep.getStringBox(text, &r);
  bbep.drawString(text, center_x - r.w / 2, baseline);
}

// The panel (UC8179) keeps its last image through deep sleep, so only the box's window is written and
// refreshed: the rest of the screen stays. writeRegion() puts the controller in partial-window mode (PTIN), which the
// refresh keeps to the window; hold_menu_end() takes it out (PTOU) so the next full-screen write covers the whole
// panel. The refresh doesn't wait, so the button is read while it runs.
static void draw_hold_menu(const HoldMenuState &state) {
  const int item = state.item;
  const char *const items[] = {"Special function", "Settings", "Reset"};
  const int item_count = sizeof(items) / sizeof(items[0]);
  const char help[] = "Hold for next, release to select";
  const char resetting[] = "Resetting..."; // the font has no ellipsis

  const bool first = !hold_box_active;
  if (!begin_hold_box()) return;
  bbep.setFont(nicoclean_8);
  bbep.setTextColor(BBEP_BLACK, BBEP_WHITE);

  // getStringBox() measures from the cursor (the baseline): rect.y - cursor y is the top's offset
  BB_RECT item_r, help_r;
  bbep.setCursor(0, 0);
  bbep.getStringBox(items[0], &item_r);
  bbep.getStringBox(help, &help_r);

  // The first item's name is the widest: leave room for half of it past both ends of the rail
  const int rail_w = (item_count - 1) * HOLD_ITEM_STEP + HOLD_STOP_SIZE;
  const int overhang = (item_r.w - HOLD_STOP_SIZE + 1) / 2;
  const int inset = HOLD_BOX_BORDER + HOLD_BOX_PADDING;
  const int w = rail_w + 2 * overhang + 2 * inset;
  const int h = HOLD_STOP_SIZE + HOLD_ITEM_GAP - item_r.y + HOLD_HELP_GAP + help_r.h + 2 * inset;
  const int y = (bbep.height() - h) / 2;

  // writeRegion() works in whole bytes: keep the window's x and w multiples of 8
  const int win_w = (w + 2 * HOLD_BOX_MARGIN + 7) & ~7;
  const int win_h = h + 2 * HOLD_BOX_MARGIN;
  const int win_x = ((bbep.width() - win_w) / 2) & ~7;
  const int win_y = y - HOLD_BOX_MARGIN;
  const int x = win_x + (win_w - w) / 2;

  bbep.fillRect(win_x, win_y, win_w, win_h, BBEP_WHITE);
  const int edges[] = {0, HOLD_BOX_OUTER, HOLD_BOX_OUTER + HOLD_BOX_GAP, HOLD_BOX_BORDER};
  for (int i = 0; i < 4; i++) { // black, white, black, white: each fills the inside of the last
    const int e = edges[i];
    bbep.fillRect(x + e, y + e, w - 2 * e, h - 2 * e, i % 2 ? BBEP_WHITE : BBEP_BLACK);
  }
  // From one step to the next, white only ever turns black: the rail fills and text is added, nothing is erased
  const int left = x + inset + overhang, top = y + inset;
  for (int i = 0; i < item_count - 1; i++) {
    const bool passed = i < item, current = i == item;
    draw_hold_tube(left + i * HOLD_ITEM_STEP, top, passed ? 1 : (current ? state.step : 0), passed ? 1 : state.steps);
  }
  const int baseline = top + HOLD_STOP_SIZE + HOLD_ITEM_GAP - item_r.y;
  for (int i = 0; i < item_count; i++) {
    const int stop_x = left + i * HOLD_ITEM_STEP, center_x = stop_x + HOLD_STOP_SIZE / 2;
    draw_hold_stop(stop_x, top, i <= item);
    draw_hold_text(items[i], center_x, baseline);
    if (i == item && i == item_count - 1) { // the reset, which doesn't wait for a release
      draw_hold_text(resetting, center_x, baseline + HOLD_LINE_GAP - item_r.y);
    }
  }
  draw_hold_text(help, x + w / 2, baseline + HOLD_HELP_GAP - help_r.y);

  bbep.writeRegion(win_x, win_y, win_w, win_h, PLANE_0);
  // The first box goes over any image, grayscale included, so every pixel of it is driven. After that
  // the panel knows what the window shows.
  load_hold_waveform(first ? HOLD_DRIVE_ALL : HOLD_DRIVE_CHANGED);
  hold_panel_cmd(UC8151_DRF, {0x00});
  Log_info("Button hold item %d, progress %d/%d", item, state.step, state.steps);
  hold_shown = state;
}

void hold_menu_update(unsigned long held) {
  if (held < BUTTON_MEDIUM_HOLD_TIME) return;
  const HoldMenuState state = hold_menu_state(held);
  if (hold_box_active) {
    if (state == hold_shown) return;
    // One refresh at a time, so a step may be skipped. The reset is the last, so it waits for its turn.
    if (held >= BUTTON_SOFT_RESET_TIME) bbep.wait();
    if (bbep.isBusy()) return;
  }
  draw_hold_menu(state);
}

void hold_menu_end(void) {
  if (!hold_box_active) return;
  bbep.wait();
  bbep.writeCmd(UC8151_PTOU);
  bbep.freeBuffer();
  hold_box_active = false;
}

#else

void hold_menu_update(unsigned long held) {}
void hold_menu_end(void) {}

#endif // BB_EPAPER
