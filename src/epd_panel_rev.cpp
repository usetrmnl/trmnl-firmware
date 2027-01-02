#include <board_config.h>
#include <epd_driver.h>
#include <epd_panel_rev.h>
#include <globals.h>
#include <inttypes.h>

#ifdef BB_EPAPER
static void WriteSPIByte(uint8_t data) {
  for (int i = 0; i < 8; i++) {
    digitalWrite(pDevice->epd_mosi_pin, (data & 0x80) ? 1 : 0);
    digitalWrite(pDevice->epd_sck_pin, 1);
    digitalWrite(pDevice->epd_sck_pin, 0);
    data <<= 1;
  }
}

static uint8_t ReadSPIByte(void) {
  uint8_t u8 = 0;
  for (int i = 0; i < 8; i++) {
    digitalWrite(pDevice->epd_sck_pin, 1);
    digitalWrite(pDevice->epd_sck_pin, 0);
    u8 <<= 1;
    u8 |= digitalRead(pDevice->epd_mosi_pin);
  }
  return u8;
}

// The UC8179 drives each bit while SCK is high; ReadSPIByte() samples after the fall and shifts every byte left by one
static uint8_t ReadSPIByteWhileClockHigh(void) {
  uint8_t u8 = 0;
  for (int i = 0; i < 8; i++) {
    digitalWrite(pDevice->epd_sck_pin, 1);
    u8 = (u8 << 1) | digitalRead(pDevice->epd_mosi_pin);
    digitalWrite(pDevice->epd_sck_pin, 0);
  }
  return u8;
}
#if defined(BOARD_TRMNL) && defined(TRMNL_RAPID)
static bool warm_enough;

static int read_temperature() {
  if (!digitalRead(pDevice->epd_busy_pin)) return -128;
  digitalWrite(pDevice->epd_dc_pin, LOW);
  digitalWrite(pDevice->epd_cs_pin, LOW);
  pinMode(pDevice->epd_mosi_pin, OUTPUT);
  WriteSPIByte(0x40);
  digitalWrite(pDevice->epd_dc_pin, HIGH);
  pinMode(pDevice->epd_mosi_pin, INPUT);
  delay(20);
  int degrees = (int8_t)ReadSPIByteWhileClockHigh();
  ReadSPIByteWhileClockHigh();
  digitalWrite(pDevice->epd_cs_pin, HIGH);
  return degrees;
}

bool rapid_temperature_ok() { return warm_enough; }
#endif

/**
 * @brief Function to read the EPD revision to know what temperature profile to use
 * @param none
 * @return 32-bit value read from the panel's revision (REV) command
 */
uint32_t get_panel_rev(void) {
  uint32_t u32 = 0;
  uint8_t u8;
  bool bSolomon = false; // assume the panel has an UltraChip controller

  if (pDevice->epd_mosi_pin == 0 && pDevice->epd_sck_pin == 0) { // pre-defined PCB+display in bb_epaper; pins unknown
    return 0;
  }
    // Initialize the SPI bus in 'bit-bang' mode before running the normal init sequence
    // This will allow us to use MOSI as a bidirectional line for reading data from the panel
  pinMode(pDevice->epd_sck_pin, OUTPUT);
  pinMode(pDevice->epd_cs_pin, OUTPUT);
  digitalWrite(pDevice->epd_cs_pin, 1);
  pinMode(pDevice->epd_rst_pin, OUTPUT);
  pinMode(pDevice->epd_dc_pin, OUTPUT);
  pinMode(pDevice->epd_busy_pin, INPUT);

    // Reset the panel
  digitalWrite(pDevice->epd_rst_pin, 0);
  delay(20);
  digitalWrite(pDevice->epd_rst_pin, 1);
  delay(20);
  if (digitalRead(pDevice->epd_busy_pin) == 0) { // it's a SSD16xx; different command and output
    bSolomon = true;
  }
  digitalWrite(pDevice->epd_dc_pin, 0); // command mode
  digitalWrite(pDevice->epd_cs_pin, 0);
  pinMode(pDevice->epd_mosi_pin, OUTPUT);
  if (bSolomon) {
    WriteSPIByte(0x2e); // Read the "Display Option"
  } else {
    WriteSPIByte(0x70); // Revision (REV) command
  }
  digitalWrite(pDevice->epd_dc_pin, 1); // data mode
  pinMode(pDevice->epd_mosi_pin, INPUT);
  for (int i = 0; i < 7; i++) {
    // SSD16xx panels keep the old timing: the 4.26" panel check in display_init() matches a value read with it
    u8 = bSolomon ? ReadSPIByte() : ReadSPIByteWhileClockHigh();
    if (i >= 3) { // first 3 bytes are 0xff
      u32 <<= 8;
      u32 |= u8;
    }
  }
  digitalWrite(pDevice->epd_cs_pin, 1);
#if defined(BOARD_TRMNL) && defined(TRMNL_RAPID)
  // Sample before SPI takes over the bidirectional data pin. Discard the first conversion after reset.
  warm_enough = false;
  if (!bSolomon && u32 == 0xffffff0c && digitalRead(pDevice->epd_busy_pin)) {
    read_temperature();
    delay(150);
    int first = read_temperature();
    warm_enough = first >= 20;
    for (int i = 0; i < 2 && warm_enough; ++i) {
      delay(100);
      int t = read_temperature();
      warm_enough = t >= 20 && abs(first - t) <= 1;
    }
  }
#endif
  return u32;
} /* get_panel_rev() */
#endif // BB_EPAPER

String display_panel_rev_string(void) {
  if (panel_rev == 0) {
    return String();
  }
  char sz[9];
  snprintf(sz, sizeof(sz), "%08" PRIx32, panel_rev);
  return String(sz);
} /* display_panel_rev_string() */
