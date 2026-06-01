#pragma once

// Encoder debug printing.

void Print_Encoder_Debug() {
  if (!ENABLE_ENCODER_DEBUG || !ENABLE_DEBUG_PRINT) {
    return;
  }

  static uint32_t lastMs = 0;
  const uint32_t now = millis();
  if (now - lastMs < 100) {
    return;
  }
  lastMs = now;

  if (ENCODER_DEBUG_MODE == 1) {
    Read_ALL_Enconder();
    Serial.print("ALL M1:");
    Serial.print(Encoder_Now[0]);
    Serial.print(" M2:");
    Serial.print(Encoder_Now[1]);
    Serial.print(" M3:");
    Serial.print(Encoder_Now[2]);
    Serial.print(" M4:");
    Serial.println(Encoder_Now[3]);
  } else {
    Read_10_Enconder();
    Serial.print("10ms M1:");
    Serial.print(Encoder_Offset[0]);
    Serial.print(" M2:");
    Serial.print(Encoder_Offset[1]);
    Serial.print(" M3:");
    Serial.print(Encoder_Offset[2]);
    Serial.print(" M4:");
    Serial.println(Encoder_Offset[3]);
  }
}
