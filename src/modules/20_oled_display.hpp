#pragma once

// SSD1306 OLED drawing and display rendering.

bool OLED_Write_Block(uint8_t control, const uint8_t *data, size_t len) {
  if (data == nullptr || len == 0) {
    return false;
  }

  Wire.beginTransmission(SSD1306_I2C_ADDR);
  Wire.write(control);
  for (size_t i = 0; i < len; i++) {
    Wire.write(data[i]);
  }
  return (Wire.endTransmission() == 0);
}

bool OLED_Write_Command(uint8_t command) {
  return OLED_Write_Block(0x00, &command, 1);
}

bool OLED_Write_Data_Chunk(const uint8_t *data, size_t len) {
  return OLED_Write_Block(0x40, data, len);
}

void OLED_ClearBuffer() {
  memset(gOledBuffer, 0, sizeof(gOledBuffer));
}

void OLED_DrawPixel(int16_t x, int16_t y, bool on = true) {
  if (x < 0 || y < 0 || x >= OLED_WIDTH || y >= OLED_HEIGHT) {
    return;
  }

  const uint16_t index = static_cast<uint16_t>(x + ((y / 8) * OLED_WIDTH));
  const uint8_t bitMask = static_cast<uint8_t>(1U << (y & 0x07));
  if (on) {
    gOledBuffer[index] |= bitMask;
  } else {
    gOledBuffer[index] &= static_cast<uint8_t>(~bitMask);
  }
}

void OLED_DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1) {
  int16_t dx = abs(x1 - x0);
  const int16_t sx = (x0 < x1) ? 1 : -1;
  int16_t dy = -abs(y1 - y0);
  const int16_t sy = (y0 < y1) ? 1 : -1;
  int16_t err = dx + dy;

  while (true) {
    OLED_DrawPixel(x0, y0, true);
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

const uint8_t *OLED_Font5x7(char c) {
  static const uint8_t kSpace[5] = {0x00, 0x00, 0x00, 0x00, 0x00};
  static const uint8_t kColon[5] = {0x00, 0x36, 0x36, 0x00, 0x00};
  static const uint8_t kDash[5] = {0x08, 0x08, 0x08, 0x08, 0x08};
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
  static const uint8_t kA[5] = {0x7E, 0x11, 0x11, 0x11, 0x7E};
  static const uint8_t kB[5] = {0x7F, 0x49, 0x49, 0x49, 0x36};
  static const uint8_t kC[5] = {0x3E, 0x41, 0x41, 0x41, 0x22};
  static const uint8_t kD[5] = {0x7F, 0x41, 0x41, 0x22, 0x1C};
  static const uint8_t kE[5] = {0x7F, 0x49, 0x49, 0x49, 0x41};
  static const uint8_t kF[5] = {0x7F, 0x09, 0x09, 0x09, 0x01};
  static const uint8_t kG[5] = {0x3E, 0x41, 0x49, 0x49, 0x7A};
  static const uint8_t kH[5] = {0x7F, 0x08, 0x08, 0x08, 0x7F};
  static const uint8_t kI[5] = {0x00, 0x41, 0x7F, 0x41, 0x00};
  static const uint8_t kJ[5] = {0x20, 0x40, 0x41, 0x3F, 0x01};
  static const uint8_t kK[5] = {0x7F, 0x08, 0x14, 0x22, 0x41};
  static const uint8_t kL[5] = {0x7F, 0x40, 0x40, 0x40, 0x40};
  static const uint8_t kM[5] = {0x7F, 0x02, 0x0C, 0x02, 0x7F};
  static const uint8_t kN[5] = {0x7F, 0x04, 0x08, 0x10, 0x7F};
  static const uint8_t kO[5] = {0x3E, 0x41, 0x41, 0x41, 0x3E};
  static const uint8_t kP[5] = {0x7F, 0x09, 0x09, 0x09, 0x06};
  static const uint8_t kQ[5] = {0x3E, 0x41, 0x51, 0x21, 0x5E};
  static const uint8_t kR[5] = {0x7F, 0x09, 0x19, 0x29, 0x46};
  static const uint8_t kS[5] = {0x46, 0x49, 0x49, 0x49, 0x31};
  static const uint8_t kT[5] = {0x01, 0x01, 0x7F, 0x01, 0x01};
  static const uint8_t kU[5] = {0x3F, 0x40, 0x40, 0x40, 0x3F};
  static const uint8_t kV[5] = {0x1F, 0x20, 0x40, 0x20, 0x1F};
  static const uint8_t kW[5] = {0x7F, 0x20, 0x18, 0x20, 0x7F};
  static const uint8_t kX[5] = {0x63, 0x14, 0x08, 0x14, 0x63};
  static const uint8_t kY[5] = {0x03, 0x04, 0x78, 0x04, 0x03};
  static const uint8_t kZ[5] = {0x61, 0x51, 0x49, 0x45, 0x43};

  if (c >= 'a' && c <= 'z') {
    c = static_cast<char>(c - 32);
  }

  switch (c) {
    case '0': return k0;
    case '1': return k1;
    case '2': return k2;
    case '3': return k3;
    case '4': return k4;
    case '5': return k5;
    case '6': return k6;
    case '7': return k7;
    case '8': return k8;
    case '9': return k9;
    case 'A': return kA;
    case 'B': return kB;
    case 'C': return kC;
    case 'D': return kD;
    case 'E': return kE;
    case 'F': return kF;
    case 'G': return kG;
    case 'H': return kH;
    case 'I': return kI;
    case 'J': return kJ;
    case 'K': return kK;
    case 'L': return kL;
    case 'M': return kM;
    case 'N': return kN;
    case 'O': return kO;
    case 'P': return kP;
    case 'Q': return kQ;
    case 'R': return kR;
    case 'S': return kS;
    case 'T': return kT;
    case 'U': return kU;
    case 'V': return kV;
    case 'W': return kW;
    case 'X': return kX;
    case 'Y': return kY;
    case 'Z': return kZ;
    case ':': return kColon;
    case '-': return kDash;
    case ' ': return kSpace;
    default: return kSpace;
  }
}

void OLED_DrawChar(int16_t x, int16_t y, char c, uint8_t scale = 1) {
  const uint8_t *glyph = OLED_Font5x7(c);
  for (uint8_t col = 0; col < 5; col++) {
    for (uint8_t row = 0; row < 7; row++) {
      if ((glyph[col] >> row) & 0x01) {
        for (uint8_t dx = 0; dx < scale; dx++) {
          for (uint8_t dy = 0; dy < scale; dy++) {
            OLED_DrawPixel(x + (col * scale) + dx, y + (row * scale) + dy, true);
          }
        }
      }
    }
  }
}

void OLED_DrawString(int16_t x, int16_t y, const char *text, uint8_t scale = 1) {
  if (text == nullptr) {
    return;
  }
  while (*text != '\0') {
    OLED_DrawChar(x, y, *text, scale);
    x += static_cast<int16_t>(6 * scale);
    text++;
  }
}

bool OLED_Init() {
  if (!ENABLE_OLED_DISPLAY) {
    return false;
  }
  if (!I2C_Ping(SSD1306_I2C_ADDR)) {
    return false;
  }

  const uint8_t initSeq[] = {
      0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
      0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x12,
      0x81, 0x7F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6,
      0xAF};

  for (size_t i = 0; i < sizeof(initSeq); i++) {
    if (!OLED_Write_Command(initSeq[i])) {
      return false;
    }
  }

  OLED_ClearBuffer();
  return true;
}

void OLED_Update() {
  if (!gOledDetected) {
    return;
  }

  for (uint8_t page = 0; page < 8; page++) {
    OLED_Write_Command(static_cast<uint8_t>(0xB0 + page));
    OLED_Write_Command(0x00);
    OLED_Write_Command(0x10);

    for (uint8_t col = 0; col < OLED_WIDTH; col += 16) {
      OLED_Write_Data_Chunk(&gOledBuffer[(page * OLED_WIDTH) + col], 16);
    }
  }
}

void Display_Set_Line_Hud_State(const char *stateText) {
  if (stateText == nullptr) {
    return;
  }
  strncpy(gLineHudState, stateText, sizeof(gLineHudState) - 1);
  gLineHudState[sizeof(gLineHudState) - 1] = '\0';
}

void Display_Render_Line_Hud() {
  OLED_DrawString(0, 0, "LINE SENSE", 1);
  OLED_DrawString(0, 14,
                  (gLastTrackMode == TRACK_MODE_LOST) ? "LOST" :
                  ((gLastTrackMode == TRACK_MODE_FINISH || gLastTrackMode == TRACK_MODE_OFFTRACK ||
                    gLastTrackMode == TRACK_MODE_WAIT_IR || gLastTrackMode == TRACK_MODE_OBS_WAIT)
                       ? "STOP"
                       : "TRACK"),
                  2);
  OLED_DrawString(0, 42, gLineHudState, 2);
}

void Display_Render_Radar(uint32_t nowMs) {
  OLED_DrawString(0, 0, "RADAR", 2);

  if (gObstacleDisplaySide == 0) {
    OLED_DrawString(0, 22, "SCANNING", 1);
    const bool sweepRight = ((nowMs / 600UL) % 2UL) == 0UL;
    const int16_t centerX = OLED_WIDTH / 2;
    const int16_t baseY = OLED_RADAR_BASE_Y;
    const int16_t dx = sweepRight ? 26 : -26;
    OLED_DrawLine(centerX, baseY, centerX + dx, baseY - 12);
    return;
  }

  OLED_DrawString(0, 18, gObstacleDisplaySide < 0 ? "OBSTACLE LEFT" : "OBSTACLE RIGHT", 1);

  const float progress = constrain(static_cast<float>(nowMs - gRadarViewStartMs) /
                                       static_cast<float>(RADAR_VIEW_DURATION_MS),
                                   0.0f, 1.0f);
  const float angleDeg = 30.0f * (1.0f - progress);
  const float angleRad = angleDeg * 0.01745329252f;
  const float length = 42.0f;
  const int16_t centerX = OLED_WIDTH / 2;
  const int16_t baseY = OLED_RADAR_BASE_Y;
  const int16_t dir = (gObstacleDisplaySide < 0) ? -1 : 1;
  const int16_t endX = static_cast<int16_t>(centerX + dir * static_cast<int16_t>(roundf(cosf(angleRad) * length)));
  const int16_t endY = static_cast<int16_t>(baseY - static_cast<int16_t>(roundf(sinf(angleRad) * length)));

  OLED_DrawLine(centerX, baseY, endX, endY);

  if (((nowMs / 250UL) % 2UL) == 0UL) {
    for (int8_t dx = -1; dx <= 1; dx++) {
      for (int8_t dy = -1; dy <= 1; dy++) {
        OLED_DrawPixel(endX + dx, endY + dy, true);
      }
    }
  }
}

void Display_Render(uint32_t nowMs) {
  if (!ENABLE_OLED_DISPLAY) {
    return;
  }
  if (!gOledDetected) {
    return;
  }

  static uint32_t lastUpdateMs = 0;
  if ((nowMs - lastUpdateMs) < OLED_UPDATE_PERIOD_MS) {
    return;
  }
  lastUpdateMs = nowMs;

  if (gRaceFinished) {
    gDisplayMode = DISPLAY_LINE_HUD;
    Display_Set_Line_Hud_State("STOP");
  } else if (gDisplayMode == DISPLAY_RADAR_VIEW &&
             (nowMs - gRadarViewStartMs) >= RADAR_VIEW_DURATION_MS) {
    gDisplayMode = DISPLAY_LINE_HUD;
  }

  OLED_ClearBuffer();
  if (gDisplayMode == DISPLAY_RADAR_VIEW) {
    Display_Render_Radar(nowMs);
  } else {
    Display_Render_Line_Hud();
  }
  OLED_Update();
}
