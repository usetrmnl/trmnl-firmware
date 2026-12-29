#include <board_config.h>
#include <config.h>
#include <display_internal.h>
#include <display_widgets.h>
#include <globals.h>
#include <hold_menu.h>
#include <trmnl_log.h>

#include "displayed_image.h"
#include "fonts.h"

#ifdef BB_EPAPER
// Two concentric borders: 1 px, a 2 px gap, 2 px
#define HOLD_BOX_OUTER   1
#define HOLD_BOX_GAP     2
#define HOLD_BOX_INNER   2
#define HOLD_BOX_BORDER  (HOLD_BOX_OUTER + HOLD_BOX_GAP + HOLD_BOX_INNER)
#define HOLD_BOX_MARGIN  8  // white around the box
#define HOLD_BOX_PADDING 32
// The rail: a stop per item, joined by tubes, with the names below
#define HOLD_STOP_SIZE   26 // diameter
#define HOLD_STOP_BORDER 3
#define HOLD_TUBE_W      108 // divisible by its 3 and 9 steps
#define HOLD_TUBE_H      12
#define HOLD_TUBE_BORDER 2
#define HOLD_ITEM_STEP   (HOLD_STOP_SIZE + HOLD_TUBE_W)
#define HOLD_ITEM_GAP    14 // rail to names
#define HOLD_LINE_GAP    10 // "Reset" to "Resetting..."
#define HOLD_HELP_GAP    40 // names to help text

// The rail rests on an item, then fills toward the next (ms)
#define HOLD_DWELL_TIME  2000
#define HOLD_STEP_TIME   1000 // per step; the last one lands on the next item

// The item reached, and how much of the tube to the next one is filled
struct HoldMenuState {
  int item, step, steps;
  bool operator==(const HoldMenuState &other) const { return item == other.item && step == other.step; }
};

static bool hold_box_active = false;
static HoldMenuState hold_shown; // valid while hold_box_active

static HoldMenuState hold_menu_state(unsigned long held) {
  if (held >= BUTTON_SOFT_RESET_TIME) return {2, 0, 1};
  const bool settings = held >= BUTTON_HOLD_TIME;
  const unsigned long fill_from = (settings ? BUTTON_HOLD_TIME : BUTTON_MEDIUM_HOLD_TIME) + HOLD_DWELL_TIME;
  const unsigned long to = settings ? BUTTON_SOFT_RESET_TIME : BUTTON_HOLD_TIME;
  const int step = held < fill_from ? 0 : (held - fill_from) / HOLD_STEP_TIME + 1;
  return {settings ? 1 : 0, step, (int)((to - fill_from) / HOLD_STEP_TIME) + 1};
}

enum HoldRefresh { HOLD_DRIVE_ALL, HOLD_DRIVE_CHANGED };

static bool begin_hold_box(void) {
  if (hold_box_active) return true;
  if (pDevice->panel_set != EPD_75) return false;
  display_init();
  // The original panel's setup for every temperature profile: profile A's uses the panel's built-in waveform, which
  // looks bad here. The panel stays on between steps.
//  const int panel_type = bbep.getPanelType();
  bbep.setPanelType(EP75_800x480);
  bbep.sendInit(REFRESH_PARTIAL);
//  bbep.setPanelType(panel_type);
  display_prepare_message();
  hold_box_active = true;
  DisplayedImage::cover(); // redraw the image even if the server sends the same one
  return true;
}

static void draw_hold_stop(int x, int y, bool reached) {
  display_fill_pill(x, y, HOLD_STOP_SIZE, HOLD_STOP_SIZE, BBEP_BLACK);
  if (reached) return;
  const int inside = HOLD_STOP_SIZE - 2 * HOLD_STOP_BORDER;
  display_fill_pill(x + HOLD_STOP_BORDER, y + HOLD_STOP_BORDER, inside, inside, BBEP_WHITE);
}

// The tube after the stop at (stop_x, y). It runs behind both stops, so draw them after it.
static void draw_hold_tube(int stop_x, int y, int step, int steps) {
  const int top = y + (HOLD_STOP_SIZE - HOLD_TUBE_H) / 2;
  bbep.fillRect(stop_x + HOLD_STOP_SIZE / 2, top, HOLD_ITEM_STEP, HOLD_TUBE_H, BBEP_BLACK);
  const int filled_to = stop_x + HOLD_STOP_SIZE + HOLD_TUBE_W * step / steps;
  const int end = stop_x + HOLD_ITEM_STEP + HOLD_STOP_SIZE / 2;
  if (step < steps) {
    bbep.fillRect(filled_to, top + HOLD_TUBE_BORDER, end - filled_to, HOLD_TUBE_H - 2 * HOLD_TUBE_BORDER, BBEP_WHITE);
  }
}

static void draw_hold_text(const char *text, int center_x, int baseline) {
  BB_RECT r;
  bbep.setCursor(0, 0);
  bbep.getStringBox(text, &r);
  bbep.drawString(text, center_x - r.w / 2, baseline);
}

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
  bbep.fillScreen(BBEP_WHITE);
  // With the cursor at 0, r.y is minus the ascent
  BB_RECT item_r, help_r;
  bbep.setCursor(0, 0);
  bbep.getStringBox(items[0], &item_r);
  bbep.getStringBox(help, &help_r);

  // The widest name, centered on the first stop, sticks out past the rail
  const int rail_w = (item_count - 1) * HOLD_ITEM_STEP + HOLD_STOP_SIZE;
  const int overhang = (item_r.w - HOLD_STOP_SIZE + 1) / 2;
  const int inset = HOLD_BOX_BORDER + HOLD_BOX_PADDING;
  const int w = rail_w + 2 * overhang + 2 * inset;
  const int h = HOLD_STOP_SIZE + HOLD_ITEM_GAP - item_r.y + HOLD_HELP_GAP + help_r.h + 2 * inset;
  const int y = (bbep.height() - h) / 2;

  // writeRegion() needs x and w to be multiples of 8
  const int win_w = (w + 2 * HOLD_BOX_MARGIN + 7) & ~7;
  const int win_h = h + 2 * HOLD_BOX_MARGIN;
  const int win_x = ((bbep.width() - win_w) / 2) & ~7;
  const int win_y = y - HOLD_BOX_MARGIN;
  const int x = win_x + (win_w - w) / 2;
  const int edges[] = {0, HOLD_BOX_OUTER, HOLD_BOX_OUTER + HOLD_BOX_GAP, HOLD_BOX_BORDER};

  if (first) {
    // set the second memory plane to white to create a black-only push from plane 0
    bbep.writePlane(PLANE_0); // all white to 'new' pixels
    bbep.fillRect(win_x, win_y, win_w, win_h, BBEP_BLACK);
    // Write the inverted region to plane 1 to force it to be painted white/black as a starting point
    // We need this when the old content is 2-bit grayscale because otherwise the differential (partial)
    // Update will interpret 2-bit grayscale as black/white and it will look wrong
    // This is an unbalanced push, but it's a minor 'infraction' of the rules
    bbep.writePlane(PLANE_0_TO_1); // black square on 'old' pixels to force white box in middle
    bbep.refresh(REFRESH_PARTIAL);
  }
  bbep.fillRect(win_x, win_y, win_w, win_h, BBEP_WHITE);
  for (int i = 0; i < 4; i++) { // each fills the inside of the last
    const int e = edges[i];
    bbep.fillRect(x + e, y + e, w - 2 * e, h - 2 * e, i % 2 ? BBEP_WHITE : BBEP_BLACK);
  }
  // Steps must only add black, never erase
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
    if (i == item && i == item_count - 1) {
      draw_hold_text(resetting, center_x, baseline + HOLD_LINE_GAP - item_r.y);
    }
  }
  draw_hold_text(help, x + w / 2, baseline + HOLD_HELP_GAP - help_r.y);

  bbep.writePlane(PLANE_0);
  bbep.refresh(REFRESH_PARTIAL);
  Log_info("Button hold item %d, progress %d/%d", item, state.step, state.steps);
  hold_shown = state;
}

void hold_menu_update(unsigned long held) {
  // No earlier: the first draw blocks, which would mistime a short press or miss a double click
  if (held < BUTTON_MEDIUM_HOLD_TIME) return;
  const HoldMenuState state = hold_menu_state(held);
  if (hold_box_active) {
    if (state == hold_shown) return;
    // Skip a step if still refreshing, but never the last
    if (held >= BUTTON_SOFT_RESET_TIME) bbep.wait();
    if (bbep.isBusy()) return;
  }
  draw_hold_menu(state);
}

void hold_menu_end(void) {
  if (!hold_box_active) return;
  bbep.freeBuffer();
  hold_box_active = false;
}

#else

void hold_menu_update(unsigned long held) {}
void hold_menu_end(void) {}

#endif // BB_EPAPER
