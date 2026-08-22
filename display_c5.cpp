#ifdef USE_C5_DISPLAY

#include "display_c5.h"
#include <Arduino.h>
#include <string.h>
#include <stdio.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_lcd_panel_io.h"

// The ST7789 vendor driver (esp_lcd_new_panel_st7789 / esp_lcd_st7789.h) is
// an out-of-tree IDF managed component LilyGO's own example pulls in via
// idf_component.yml — it isn't bundled with arduino-esp32, so we talk to
// the panel with raw ST7789 commands over esp_lcd_panel_io_tx_param/
// tx_color instead of the vendor helper.

// LilyGO T-Display C5 (ESP32-C5): 1.9" 170x320 ST7789 IPS over SPI2.
// Pins from the repo's canonical include/board_config.h — NOT from
// examples/lcd/lcd.ino, whose local #defines (LCD_PIN_CS=3, LCD_PIN_RST=0)
// are wrong for this board: GPIO3 is actually I2C SCL and GPIO0 is the
// user button, not the LCD reset line. Using those silently produced a
// black screen (backlight on, but CS never asserted so the ST7789 never
// saw a single command).
#define C5_LCD_CS   26
#define C5_LCD_DC   8
#define C5_LCD_RST  23
#define C5_LCD_MOSI 9
#define C5_LCD_SCLK 7
#define C5_LCD_BL   25
#define C5_LCD_W    170
#define C5_LCD_H    320
#define C5_LCD_HZ   20000000

// Standard Adafruit_GFX 5x7 font, indexed directly by ASCII code (BSD
// licensed, from adafruit/Adafruit-GFX-Library glcdfont.c).
static const uint8_t FONT5X7[] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x3E, 0x5B, 0x4F, 0x5B, 0x3E, 0x3E, 0x6B,
    0x4F, 0x6B, 0x3E, 0x1C, 0x3E, 0x7C, 0x3E, 0x1C, 0x18, 0x3C, 0x7E, 0x3C,
    0x18, 0x1C, 0x57, 0x7D, 0x57, 0x1C, 0x1C, 0x5E, 0x7F, 0x5E, 0x1C, 0x00,
    0x18, 0x3C, 0x18, 0x00, 0xFF, 0xE7, 0xC3, 0xE7, 0xFF, 0x00, 0x18, 0x24,
    0x18, 0x00, 0xFF, 0xE7, 0xDB, 0xE7, 0xFF, 0x30, 0x48, 0x3A, 0x06, 0x0E,
    0x26, 0x29, 0x79, 0x29, 0x26, 0x40, 0x7F, 0x05, 0x05, 0x07, 0x40, 0x7F,
    0x05, 0x25, 0x3F, 0x5A, 0x3C, 0xE7, 0x3C, 0x5A, 0x7F, 0x3E, 0x1C, 0x1C,
    0x08, 0x08, 0x1C, 0x1C, 0x3E, 0x7F, 0x14, 0x22, 0x7F, 0x22, 0x14, 0x5F,
    0x5F, 0x00, 0x5F, 0x5F, 0x06, 0x09, 0x7F, 0x01, 0x7F, 0x00, 0x66, 0x89,
    0x95, 0x6A, 0x60, 0x60, 0x60, 0x60, 0x60, 0x94, 0xA2, 0xFF, 0xA2, 0x94,
    0x08, 0x04, 0x7E, 0x04, 0x08, 0x10, 0x20, 0x7E, 0x20, 0x10, 0x08, 0x08,
    0x2A, 0x1C, 0x08, 0x08, 0x1C, 0x2A, 0x08, 0x08, 0x1E, 0x10, 0x10, 0x10,
    0x10, 0x0C, 0x1E, 0x0C, 0x1E, 0x0C, 0x30, 0x38, 0x3E, 0x38, 0x30, 0x06,
    0x0E, 0x3E, 0x0E, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x5F,
    0x00, 0x00, 0x00, 0x07, 0x00, 0x07, 0x00, 0x14, 0x7F, 0x14, 0x7F, 0x14,
    0x24, 0x2A, 0x7F, 0x2A, 0x12, 0x23, 0x13, 0x08, 0x64, 0x62, 0x36, 0x49,
    0x56, 0x20, 0x50, 0x00, 0x08, 0x07, 0x03, 0x00, 0x00, 0x1C, 0x22, 0x41,
    0x00, 0x00, 0x41, 0x22, 0x1C, 0x00, 0x2A, 0x1C, 0x7F, 0x1C, 0x2A, 0x08,
    0x08, 0x3E, 0x08, 0x08, 0x00, 0x80, 0x70, 0x30, 0x00, 0x08, 0x08, 0x08,
    0x08, 0x08, 0x00, 0x00, 0x60, 0x60, 0x00, 0x20, 0x10, 0x08, 0x04, 0x02,
    0x3E, 0x51, 0x49, 0x45, 0x3E, 0x00, 0x42, 0x7F, 0x40, 0x00, 0x72, 0x49,
    0x49, 0x49, 0x46, 0x21, 0x41, 0x49, 0x4D, 0x33, 0x18, 0x14, 0x12, 0x7F,
    0x10, 0x27, 0x45, 0x45, 0x45, 0x39, 0x3C, 0x4A, 0x49, 0x49, 0x31, 0x41,
    0x21, 0x11, 0x09, 0x07, 0x36, 0x49, 0x49, 0x49, 0x36, 0x46, 0x49, 0x49,
    0x29, 0x1E, 0x00, 0x00, 0x14, 0x00, 0x00, 0x00, 0x40, 0x34, 0x00, 0x00,
    0x00, 0x08, 0x14, 0x22, 0x41, 0x14, 0x14, 0x14, 0x14, 0x14, 0x00, 0x41,
    0x22, 0x14, 0x08, 0x02, 0x01, 0x59, 0x09, 0x06, 0x3E, 0x41, 0x5D, 0x59,
    0x4E, 0x7C, 0x12, 0x11, 0x12, 0x7C, 0x7F, 0x49, 0x49, 0x49, 0x36, 0x3E,
    0x41, 0x41, 0x41, 0x22, 0x7F, 0x41, 0x41, 0x41, 0x3E, 0x7F, 0x49, 0x49,
    0x49, 0x41, 0x7F, 0x09, 0x09, 0x09, 0x01, 0x3E, 0x41, 0x41, 0x51, 0x73,
    0x7F, 0x08, 0x08, 0x08, 0x7F, 0x00, 0x41, 0x7F, 0x41, 0x00, 0x20, 0x40,
    0x41, 0x3F, 0x01, 0x7F, 0x08, 0x14, 0x22, 0x41, 0x7F, 0x40, 0x40, 0x40,
    0x40, 0x7F, 0x02, 0x1C, 0x02, 0x7F, 0x7F, 0x04, 0x08, 0x10, 0x7F, 0x3E,
    0x41, 0x41, 0x41, 0x3E, 0x7F, 0x09, 0x09, 0x09, 0x06, 0x3E, 0x41, 0x51,
    0x21, 0x5E, 0x7F, 0x09, 0x19, 0x29, 0x46, 0x26, 0x49, 0x49, 0x49, 0x32,
    0x03, 0x01, 0x7F, 0x01, 0x03, 0x3F, 0x40, 0x40, 0x40, 0x3F, 0x1F, 0x20,
    0x40, 0x20, 0x1F, 0x3F, 0x40, 0x38, 0x40, 0x3F, 0x63, 0x14, 0x08, 0x14,
    0x63, 0x03, 0x04, 0x78, 0x04, 0x03, 0x61, 0x59, 0x49, 0x4D, 0x43, 0x00,
    0x7F, 0x41, 0x41, 0x41, 0x02, 0x04, 0x08, 0x10, 0x20, 0x00, 0x41, 0x41,
    0x41, 0x7F, 0x04, 0x02, 0x01, 0x02, 0x04, 0x40, 0x40, 0x40, 0x40, 0x40,
    0x00, 0x03, 0x07, 0x08, 0x00, 0x20, 0x54, 0x54, 0x78, 0x40, 0x7F, 0x28,
    0x44, 0x44, 0x38, 0x38, 0x44, 0x44, 0x44, 0x28, 0x38, 0x44, 0x44, 0x28,
    0x7F, 0x38, 0x54, 0x54, 0x54, 0x18, 0x00, 0x08, 0x7E, 0x09, 0x02, 0x18,
    0xA4, 0xA4, 0x9C, 0x78, 0x7F, 0x08, 0x04, 0x04, 0x78, 0x00, 0x44, 0x7D,
    0x40, 0x00, 0x20, 0x40, 0x40, 0x3D, 0x00, 0x7F, 0x10, 0x28, 0x44, 0x00,
    0x00, 0x41, 0x7F, 0x40, 0x00, 0x7C, 0x04, 0x78, 0x04, 0x78, 0x7C, 0x08,
    0x04, 0x04, 0x78, 0x38, 0x44, 0x44, 0x44, 0x38, 0xFC, 0x18, 0x24, 0x24,
    0x18, 0x18, 0x24, 0x24, 0x18, 0xFC, 0x7C, 0x08, 0x04, 0x04, 0x08, 0x48,
    0x54, 0x54, 0x54, 0x24, 0x04, 0x04, 0x3F, 0x44, 0x24, 0x3C, 0x40, 0x40,
    0x20, 0x7C, 0x1C, 0x20, 0x40, 0x20, 0x1C, 0x3C, 0x40, 0x30, 0x40, 0x3C,
    0x44, 0x28, 0x10, 0x28, 0x44, 0x4C, 0x90, 0x90, 0x90, 0x7C, 0x44, 0x64,
    0x54, 0x4C, 0x44, 0x00, 0x08, 0x36, 0x41, 0x00, 0x00, 0x00, 0x77, 0x00,
    0x00, 0x00, 0x41, 0x36, 0x08, 0x00, 0x02, 0x01, 0x02, 0x04, 0x02,
};

// Colors, RGB565.
#define COL_BLACK   0x0000
#define COL_WHITE   0xFFFF
#define COL_GREEN   0x07E0
#define COL_DKGREEN 0x0320
#define COL_RED     0xF800
#define COL_YELLOW  0xFFE0
#define COL_GRAY    0x39C7
#define COL_TEAL    0x0451

// RSSI range for the signal-strength bar; matches main.cpp's RSSI_MIN
// floor on the weak end, typical close-range strength on the strong end.
#define RSSI_MIN_FOR_BAR (-95)
#define RSSI_MAX_FOR_BAR (-30)

// ST7789 command set (the small subset we need).
#define ST_SWRESET 0x01
#define ST_SLPOUT  0x11
#define ST_NORON   0x13
#define ST_INVON   0x21
#define ST_DISPON  0x29
#define ST_CASET   0x2A
#define ST_RASET   0x2B
#define ST_RAMWR   0x2C
#define ST_MADCTL  0x36
#define ST_COLMOD  0x3A

// Column address gap: this panel's ST7789 die is wider than the visible
// 170px glass, and the visible window starts 35 columns in — same value
// LilyGO's own example passes to esp_lcd_panel_set_gap(panel, 35, 0).
#define C5_LCD_X_GAP 35

static esp_lcd_panel_io_handle_t panelIo = NULL;
static bool panelReady = false;

// One reusable line buffer, sized for the widest possible draw call
// (full screen width) at up to 3x-scaled glyph height (24 rows). Reused
// for both solid fills and text so we never need a full 170x320
// framebuffer (which would eat ~half the chip's SRAM).
#define LINEBUF_ROWS 24
static uint16_t lineBuf[C5_LCD_W * LINEBUF_ROWS];

static void byteSwap16(uint16_t* buf, size_t n) {
  for (size_t i = 0; i < n; i++) buf[i] = (uint16_t)((buf[i] << 8) | (buf[i] >> 8));
}

static void lcdCmd(uint8_t cmd, const uint8_t* param = NULL, size_t len = 0) {
  esp_lcd_panel_io_tx_param(panelIo, cmd, param, len);
}

static void blit(int x, int y, int w, int h, uint16_t* buf) {
  if (!panelReady) return;
  int x0 = x + C5_LCD_X_GAP, x1 = x + w - 1 + C5_LCD_X_GAP;
  int y0 = y, y1 = y + h - 1;
  uint8_t caset[4] = {(uint8_t)(x0 >> 8), (uint8_t)x0, (uint8_t)(x1 >> 8), (uint8_t)x1};
  uint8_t raset[4] = {(uint8_t)(y0 >> 8), (uint8_t)y0, (uint8_t)(y1 >> 8), (uint8_t)y1};
  lcdCmd(ST_CASET, caset, 4);
  lcdCmd(ST_RASET, raset, 4);
  // esp_lcd wants big-endian RGB565 over SPI for this panel.
  byteSwap16(buf, (size_t)w * h);
  esp_lcd_panel_io_tx_color(panelIo, ST_RAMWR, buf, (size_t)w * h * 2);
  // tx_color queues the DMA transfer and returns immediately, but lineBuf
  // is about to be overwritten by the next draw call — force a wait for
  // the transfer to actually finish (any tx_param blocks until the color
  // queue drains) before handing the buffer back.
  lcdCmd(ST_NORON);
}

static void fillRect(int x, int y, int w, int h, uint16_t color) {
  if (w <= 0 || h <= 0) return;
  if (x + w > C5_LCD_W) w = C5_LCD_W - x;
  int rowsLeft = h;
  int yy = y;
  while (rowsLeft > 0) {
    int chunk = rowsLeft > LINEBUF_ROWS ? LINEBUF_ROWS : rowsLeft;
    for (int i = 0; i < w * chunk; i++) lineBuf[i] = color;
    blit(x, yy, w, chunk, lineBuf);
    yy += chunk;
    rowsLeft -= chunk;
  }
}

static void clearScreen(uint16_t color) {
  fillRect(0, 0, C5_LCD_W, C5_LCD_H, color);
}

// Renders one line of text into lineBuf and blits it in a single
// transfer. size 1..3 (cell is 6*size wide, 8*size tall).
static int drawText(int x, int y, const char* s, int size, uint16_t fg, uint16_t bg) {
  if (size < 1) size = 1;
  if (size > 3) size = 3;
  int cellW = 6 * size;
  int cellH = 8 * size;
  int len = (int)strlen(s);
  int w = cellW * len;
  if (x + w > C5_LCD_W) {
    len = (C5_LCD_W - x) / cellW;
    w = cellW * len;
  }
  if (len <= 0 || w <= 0) return 0;

  for (int i = 0; i < w * cellH; i++) lineBuf[i] = bg;

  for (int c = 0; c < len; c++) {
    unsigned char ch = (unsigned char)s[c];
    const uint8_t* glyph = &FONT5X7[ch * 5];
    for (int col = 0; col < 5; col++) {
      uint8_t bits = glyph[col];
      for (int row = 0; row < 7; row++) {
        if (bits & (1 << row)) {
          int px0 = c * cellW + col * size;
          int py0 = row * size;
          for (int dy = 0; dy < size; dy++)
            for (int dx = 0; dx < size; dx++)
              lineBuf[(py0 + dy) * w + (px0 + dx)] = fg;
        }
      }
    }
  }
  blit(x, y, w, cellH, lineBuf);
  return w;
}

static void drawTextCentered(int y, const char* s, int size, uint16_t fg, uint16_t bg) {
  int cellW = 6 * size;
  int w = cellW * (int)strlen(s);
  int x = (C5_LCD_W - w) / 2;
  if (x < 0) x = 0;
  drawText(x, y, s, size, fg, bg);
}

// RSSI -95..-30 dBm mapped to a 0-100% horizontal bar.
static void drawSignalBar(int x, int y, int w, int h, int8_t rssi) {
  int pct = ((int)rssi - RSSI_MIN_FOR_BAR) * 100 / (RSSI_MAX_FOR_BAR - RSSI_MIN_FOR_BAR);
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  uint16_t barColor = pct > 60 ? COL_RED : (pct > 30 ? COL_YELLOW : COL_GREEN);
  fillRect(x, y, w, h, COL_GRAY);
  int filled = w * pct / 100;
  if (filled > 0) fillRect(x, y, filled, h, barColor);
}

static uint8_t lastCh = 0xFF;
static int lastHits = -1;
static bool inAlert = false;
static unsigned long alertUntilMs = 0;

void dongleDisplayInit() {
  pinMode(C5_LCD_BL, OUTPUT);
  digitalWrite(C5_LCD_BL, HIGH);

  spi_bus_config_t busCfg = {};
  busCfg.mosi_io_num = C5_LCD_MOSI;
  busCfg.miso_io_num = -1;
  busCfg.sclk_io_num = C5_LCD_SCLK;
  busCfg.quadwp_io_num = -1;
  busCfg.quadhd_io_num = -1;
  busCfg.max_transfer_sz = C5_LCD_W * LINEBUF_ROWS * 2 + 8;
  if (spi_bus_initialize(SPI2_HOST, &busCfg, SPI_DMA_CH_AUTO) != ESP_OK) return;

  esp_lcd_panel_io_spi_config_t ioCfg = {};
  ioCfg.cs_gpio_num = C5_LCD_CS;
  ioCfg.dc_gpio_num = C5_LCD_DC;
  ioCfg.spi_mode = 0;
  ioCfg.pclk_hz = C5_LCD_HZ;
  ioCfg.trans_queue_depth = 10;
  ioCfg.lcd_cmd_bits = 8;
  ioCfg.lcd_param_bits = 8;
  if (esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI2_HOST, &ioCfg, &panelIo) != ESP_OK) return;

  pinMode(C5_LCD_RST, OUTPUT);
  digitalWrite(C5_LCD_RST, HIGH);
  delay(25);
  digitalWrite(C5_LCD_RST, LOW);
  delay(25);
  digitalWrite(C5_LCD_RST, HIGH);
  delay(125);

  // Raw ST7789 init: software reset, wake, 16bpp color, MADCTL for BGR
  // order, inversion on, normal display mode, display on.
  // Note: the mirror-X bit (0x40) from LilyGO's vendor-driver example
  // (esp_lcd_panel_mirror(true,false)) mirrored our image left-right on
  // real hardware — dropped it; MADCTL is just BGR order here.
  lcdCmd(ST_SWRESET);
  delay(150);
  lcdCmd(ST_SLPOUT);
  delay(150);
  uint8_t colmod = 0x55;  // 16 bits/pixel
  lcdCmd(ST_COLMOD, &colmod, 1);
  delay(10);
  uint8_t madctl = 0x08;  // BGR
  lcdCmd(ST_MADCTL, &madctl, 1);
  lcdCmd(ST_INVON);
  lcdCmd(ST_NORON);
  delay(10);
  lcdCmd(ST_DISPON);
  delay(100);
  panelReady = true;

  clearScreen(COL_BLACK);
  fillRect(0, 0, C5_LCD_W, 26, COL_TEAL);
  drawTextCentered(6, "FLOCK-YOU", 2, COL_WHITE, COL_TEAL);
}

// Everything on the idle screen that never changes once drawn — kept
// separate from the value readouts below so a channel/detection-count
// update doesn't repaint (and flicker) "SCANNING" and the labels.
static void drawIdleStatic() {
  fillRect(0, 26, C5_LCD_W, C5_LCD_H - 26, COL_BLACK);
  drawTextCentered(50, "SCANNING", 2, COL_GREEN, COL_BLACK);
  drawText(10, 100, "CHANNEL", 1, COL_GRAY, COL_BLACK);
  drawText(10, 170, "DETECTIONS", 1, COL_GRAY, COL_BLACK);
  fillRect(0, C5_LCD_H - 20, C5_LCD_W, 20, COL_DKGREEN);
  drawTextCentered(C5_LCD_H - 16, "flock-you passive sniffer", 1, COL_WHITE, COL_DKGREEN);
}

// Just the two numeric readouts — safe to call on every channel/count
// change without touching (or flickering) the rest of the idle screen.
static void drawIdleValues(uint8_t ch, int detCount) {
  char buf[24];

  fillRect(0, 114, C5_LCD_W, 24, COL_BLACK);
  snprintf(buf, sizeof(buf), "%u", (unsigned)ch);
  drawTextCentered(114, buf, 3, COL_WHITE, COL_BLACK);

  fillRect(0, 184, C5_LCD_W, 24, COL_BLACK);
  snprintf(buf, sizeof(buf), "%d", detCount);
  drawTextCentered(184, buf, 3, detCount > 0 ? COL_YELLOW : COL_WHITE, COL_BLACK);
}

void dongleDisplayShowIdle(uint8_t ch, int detCount) {
  lastCh = ch;
  lastHits = detCount;
  inAlert = false;
  alertUntilMs = 0;
  if (!panelReady) return;

  drawIdleStatic();
  drawIdleValues(ch, detCount);
}

void dongleDisplayShowAlert(const char* method, const char* mac, int8_t rssi,
                            uint8_t ch, unsigned long alertMs) {
  lastCh = ch;
  inAlert = true;
  if (alertMs == 0) alertMs = 1;
  alertUntilMs = millis() + alertMs;
  if (!panelReady) return;

  clearScreen(COL_BLACK);
  fillRect(0, 0, C5_LCD_W, 30, COL_RED);
  drawTextCentered(8, "DETECTED", 2, COL_WHITE, COL_RED);

  int y = 44;
  drawText(6, y, "METHOD", 1, COL_GRAY, COL_BLACK);
  y += 12;
  // Wrap the method string (e.g. "wifi_wildcard_probe_ie_sig") across
  // up to 3 lines of ~24 chars so it never overflows the 170px width.
  char m[64];
  strncpy(m, method ? method : "?", sizeof(m) - 1);
  m[sizeof(m) - 1] = '\0';
  const char* p = m;
  int lines = 0;
  while (*p && lines < 3) {
    char seg[25];
    strncpy(seg, p, 24);
    seg[24] = '\0';
    drawText(6, y, seg, 1, COL_WHITE, COL_BLACK);
    y += 12;
    p += strlen(seg);
    lines++;
  }

  y += 6;
  drawText(6, y, "MAC ADDRESS", 1, COL_GRAY, COL_BLACK);
  y += 12;
  drawText(6, y, mac ? mac : "?", 2, COL_YELLOW, COL_BLACK);
  y += 24;

  char buf[24];
  drawText(6, y, "RSSI", 1, COL_GRAY, COL_BLACK);
  snprintf(buf, sizeof(buf), "%d dBm", (int)rssi);
  drawText(70, y, buf, 1, COL_WHITE, COL_BLACK);
  y += 12;
  drawSignalBar(6, y, C5_LCD_W - 12, 10, rssi);
  y += 20;

  snprintf(buf, sizeof(buf), "CH %u", (unsigned)ch);
  drawText(6, y, buf, 1, COL_GRAY, COL_BLACK);
}

bool dongleDisplayInAlert(unsigned long now) {
  return inAlert && alertUntilMs != 0 && (long)(now - alertUntilMs) < 0;
}

void dongleDisplayTick(unsigned long now, uint8_t ch, int detCount) {
  if (inAlert && alertUntilMs != 0 && (long)(now - alertUntilMs) >= 0) {
    dongleDisplayShowIdle(ch, detCount);
    return;
  }
  if (!inAlert && (ch != lastCh || detCount != lastHits)) {
    lastCh = ch;
    lastHits = detCount;
    if (panelReady) drawIdleValues(ch, detCount);
  }
}

#endif
