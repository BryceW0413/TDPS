#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

// Standalone SSD1306 0.96 inch 128x64 I2C OLED helper.
// Call OLEDView::Init() once after Wire.begin()/IIC_Motor_Init(), then call:
//   OLEDView::ShowRadar(distance01, angleDeg);
//   OLEDView::ShowEightTrack(mask);
//
// Radar angle convention:
//   angleDeg = 0   points to the right.
//   angleDeg = 90  points upward.
//   angleDeg = -90 points downward.
//
// Eight-track mask convention:
//   bit 7 = channel 1 / leftmost box, bit 0 = channel 8 / rightmost box.
//   A bit value of 1 means this channel is blocked/on-line and the box is filled.

namespace OLEDView {

constexpr uint8_t WIDTH = 128;
constexpr uint8_t HEIGHT = 64;
constexpr uint8_t DEFAULT_ADDR = 0x3C;

static uint8_t gAddr = DEFAULT_ADDR;
static uint8_t gBuffer[WIDTH * HEIGHT / 8] = {0};

bool WriteBlock(uint8_t control, const uint8_t *data, size_t len) {
  if (data == nullptr || len == 0) {
    return false;
  }

  Wire.beginTransmission(gAddr);
  Wire.write(control);
  for (size_t i = 0; i < len; i++) {
    Wire.write(data[i]);
  }
  return Wire.endTransmission() == 0;
}

bool WriteCommand(uint8_t command) {
  return WriteBlock(0x00, &command, 1);
}

bool WriteData(const uint8_t *data, size_t len) {
  return WriteBlock(0x40, data, len);
}

void ClearBuffer() {
  memset(gBuffer, 0, sizeof(gBuffer));
}

void DrawPixel(int16_t x, int16_t y, bool on = true) {
  if (x < 0 || y < 0 || x >= WIDTH || y >= HEIGHT) {
    return;
  }

  const uint16_t index = static_cast<uint16_t>(x + (y / 8) * WIDTH);
  const uint8_t mask = static_cast<uint8_t>(1U << (y & 0x07));
  if (on) {
    gBuffer[index] |= mask;
  } else {
    gBuffer[index] &= static_cast<uint8_t>(~mask);
  }
}

void DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1) {
  int16_t dx = abs(x1 - x0);
  const int16_t sx = (x0 < x1) ? 1 : -1;
  int16_t dy = -abs(y1 - y0);
  const int16_t sy = (y0 < y1) ? 1 : -1;
  int16_t err = static_cast<int16_t>(dx + dy);

  while (true) {
    DrawPixel(x0, y0, true);
    if (x0 == x1 && y0 == y1) {
      break;
    }
    const int16_t e2 = static_cast<int16_t>(2 * err);
    if (e2 >= dy) {
      err += dy;
      x0 += sx;
    }
    if (e2 <= dx) {
      err += dx;
      y0 += sy;
    }
  }
}

void DrawRect(int16_t x, int16_t y, int16_t w, int16_t h, bool fill = false) {
  if (w <= 0 || h <= 0) {
    return;
  }

  if (fill) {
    for (int16_t yy = y; yy < y + h; yy++) {
      for (int16_t xx = x; xx < x + w; xx++) {
        DrawPixel(xx, yy, true);
      }
    }
    return;
  }

  for (int16_t xx = x; xx < x + w; xx++) {
    DrawPixel(xx, y, true);
    DrawPixel(xx, y + h - 1, true);
  }
  for (int16_t yy = y; yy < y + h; yy++) {
    DrawPixel(x, yy, true);
    DrawPixel(x + w - 1, yy, true);
  }
}

void DrawCirclePoint(int16_t x, int16_t y, uint8_t radius = 2) {
  const int16_t rr = static_cast<int16_t>(radius * radius);
  for (int16_t dy = -radius; dy <= radius; dy++) {
    for (int16_t dx = -radius; dx <= radius; dx++) {
      if (dx * dx + dy * dy <= rr) {
        DrawPixel(x + dx, y + dy, true);
      }
    }
  }
}

void DrawRadarArc(int16_t cx, int16_t cy, int16_t radius) {
  int16_t lastX = cx + radius;
  int16_t lastY = cy;
  bool hasLast = false;

  for (int16_t deg = -90; deg <= 90; deg += 3) {
    const float rad = static_cast<float>(deg) * 0.01745329252f;
    const int16_t x = static_cast<int16_t>(roundf(cx + cosf(rad) * radius));
    const int16_t y = static_cast<int16_t>(roundf(cy - sinf(rad) * radius));
    if (hasLast) {
      DrawLine(lastX, lastY, x, y);
    }
    lastX = x;
    lastY = y;
    hasLast = true;
  }
}

void DrawText5x7Digit(int16_t x, int16_t y, char c) {
  static const uint8_t kSpace[5] = {0, 0, 0, 0, 0};
  static const uint8_t k0[5] = {0x3E, 0x51, 0x49, 0x45, 0x3E};
  static const uint8_t k1[5] = {0x00, 0x42, 0x7F, 0x40, 0x00};
  static const uint8_t k2[5] = {0x62, 0x51, 0x49, 0x49, 0x46};
  static const uint8_t k3[5] = {0x22, 0x41, 0x49, 0x49, 0x36};
  static const uint8_t k4[5] = {0x18, 0x14, 0x12, 0x7F, 0x10};
  static const uint8_t k5[5] = {0x2F, 0x49, 0x49, 0x49, 0x31};
  static const uint8_t k6[5] = {0x3E, 0x49, 0x49, 0x49, 0x32};
  static const uint8_t k7[5] = {0x01, 0x71, 0x09, 0x05, 0x03};
  static const uint8_t k8[5] = {0x36, 0x49, 0x49, 0x49, 0x36};
  static const uint8_t k9[5] = {0x26, 0x49, 0x49, 0x49, 0x3E};
  static const uint8_t kColon[5] = {0x00, 0x36, 0x36, 0x00, 0x00};

  const uint8_t *glyph = kSpace;
  switch (c) {
    case '0': glyph = k0; break;
    case '1': glyph = k1; break;
    case '2': glyph = k2; break;
    case '3': glyph = k3; break;
    case '4': glyph = k4; break;
    case '5': glyph = k5; break;
    case '6': glyph = k6; break;
    case '7': glyph = k7; break;
    case '8': glyph = k8; break;
    case '9': glyph = k9; break;
    case ':': glyph = kColon; break;
    default: glyph = kSpace; break;
  }

  for (uint8_t col = 0; col < 5; col++) {
    const uint8_t bits = glyph[col];
    for (uint8_t row = 0; row < 7; row++) {
      if ((bits >> row) & 0x01) {
        DrawPixel(x + col, y + row, true);
      }
    }
  }
}

void DrawTextDigits(int16_t x, int16_t y, const char *text) {
  if (text == nullptr) {
    return;
  }
  while (*text != '\0') {
    DrawText5x7Digit(x, y, *text);
    x += 6;
    text++;
  }
}

bool Init(uint8_t addr = DEFAULT_ADDR) {
  gAddr = addr;

  const uint8_t initSeq[] = {
      0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
      0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x12,
      0x81, 0x8F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6,
      0x2E, 0xAF};

  for (size_t i = 0; i < sizeof(initSeq); i++) {
    if (!WriteCommand(initSeq[i])) {
      return false;
    }
  }
  ClearBuffer();
  return true;
}

void Update() {
  for (uint8_t page = 0; page < HEIGHT / 8; page++) {
    WriteCommand(static_cast<uint8_t>(0xB0 + page));
    WriteCommand(0x00);
    WriteCommand(0x10);
    for (uint8_t col = 0; col < WIDTH; col += 16) {
      WriteData(&gBuffer[page * WIDTH + col], 16);
    }
  }
}

void Clear() {
  ClearBuffer();
  Update();
}

void ShowRadar(float distance01, float angleDeg) {
  distance01 = constrain(distance01, 0.0f, 1.0f);
  angleDeg = constrain(angleDeg, -90.0f, 90.0f);

  ClearBuffer();

  const int16_t x0 = 2;
  const int16_t y0 = 2;
  const int16_t w = 124;
  const int16_t h = 60;
  const int16_t cx = 8;
  const int16_t cy = 32;
  const int16_t maxR = 52;

  DrawRect(x0, y0, w, h, false);
  DrawLine(cx, y0 + 4, cx, y0 + h - 4);

  DrawRadarArc(cx, cy, 18);
  DrawRadarArc(cx, cy, 34);
  DrawRadarArc(cx, cy, 50);
  DrawLine(cx, cy, cx + maxR, cy);
  DrawLine(cx, cy, cx + 36, cy - 36);
  DrawLine(cx, cy, cx + 36, cy + 36);

  const float rad = angleDeg * 0.01745329252f;
  const float r = distance01 * static_cast<float>(maxR);
  const int16_t px = static_cast<int16_t>(roundf(cx + cosf(rad) * r));
  const int16_t py = static_cast<int16_t>(roundf(cy - sinf(rad) * r));
  DrawCirclePoint(px, py, 2);

  Update();
}

void ShowEightTrack(uint8_t blockedMask) {
  ClearBuffer();

  const int16_t frameX = 2;
  const int16_t frameY = 8;
  const int16_t frameW = 124;
  const int16_t frameH = 48;
  const int16_t boxW = 11;
  const int16_t boxH = 24;
  const int16_t gap = 4;
  const int16_t startX = 8;
  const int16_t boxY = 25;

  DrawRect(frameX, frameY, frameW, frameH, false);
  DrawTextDigits(8, 12, "8");

  for (uint8_t i = 0; i < 8; i++) {
    const int16_t x = static_cast<int16_t>(startX + i * (boxW + gap));
    const bool blocked = ((blockedMask >> (7 - i)) & 0x01) != 0;
    DrawRect(x, boxY, boxW, boxH, false);
    if (blocked) {
      DrawRect(x + 2, boxY + 2, boxW - 4, boxH - 4, true);
    }
  }

  Update();
}

void ShowEightTrack(const uint8_t sensorValues[8], bool blockedWhenZero = true) {
  if (sensorValues == nullptr) {
    ShowEightTrack(static_cast<uint8_t>(0));
    return;
  }

  uint8_t mask = 0;
  for (uint8_t i = 0; i < 8; i++) {
    const bool blocked = blockedWhenZero ? (sensorValues[i] == 0) : (sensorValues[i] != 0);
    if (blocked) {
      mask |= static_cast<uint8_t>(1U << (7 - i));
    }
  }
  ShowEightTrack(mask);
}

}  // namespace OLEDView
