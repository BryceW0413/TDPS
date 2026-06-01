#pragma once

// I2C scan helpers and DS3231 RTC polling.

bool I2C_Ping(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

void Print_I2C_Scan_Result(bool forceScan = false) {
  if (!(ENABLE_DEBUG_PRINT || ENABLE_I2C_SCAN_SERIAL_DEBUG)) {
    return;
  }
  if (!forceScan && !ENABLE_STARTUP_I2C_FULL_SCAN) {
    Serial.println("I2C full scan skipped at startup. Send 'i' in serial monitor to scan manually.");
    return;
  }
  uint8_t found = 0;
  Serial.println("I2C scan start...");
  for (uint8_t addr = 1; addr < 0x78; addr++) {
    if (I2C_Ping(addr)) {
      found++;
      Serial.print("  found 0x");
      if (addr < 0x10) {
        Serial.print('0');
      }
      Serial.println(addr, HEX);
    }
  }
  Serial.print("I2C devices found: ");
  Serial.println(found);
}

void Print_I2C_Ping_Status() {
  if (!(ENABLE_DEBUG_PRINT || ENABLE_I2C_SCAN_SERIAL_DEBUG)) {
    return;
  }

  if (MOTOR_CHASSIS_USE_UART) {
    Serial.println("Motor I2C ping: SKIP (chassis UART)");
  } else {
    const bool motorI2CAckNow = I2C_Ping(Motor_model_ADDR);
    Serial.print("Motor I2C ping 0x");
    if (Motor_model_ADDR < 0x10) {
      Serial.print('0');
    }
    Serial.print(Motor_model_ADDR, HEX);
    Serial.print(": ");
    Serial.println(motorI2CAckNow ? "OK" : "FAIL");
  }

  if (IR_INPUT_MODE == 0) {
    const bool irI2CAckNow = I2C_Ping(IR_I2C_ADDR);
    Serial.print("IR I2C ping 0x");
    if (IR_I2C_ADDR < 0x10) {
      Serial.print('0');
    }
    Serial.print(IR_I2C_ADDR, HEX);
    Serial.print(": ");
    Serial.println(irI2CAckNow ? "OK" : "FAIL");
  }

  const bool rtcAckNow = I2C_Ping(DS3231_I2C_ADDR);
  Serial.print("DS3231 I2C ping 0x");
  Serial.print(DS3231_I2C_ADDR, HEX);
  Serial.print(": ");
  Serial.println(rtcAckNow ? "OK" : "FAIL");

  const bool oledAckNow = I2C_Ping(SSD1306_I2C_ADDR);
  Serial.print("OLED I2C ping 0x");
  Serial.print(SSD1306_I2C_ADDR, HEX);
  Serial.print(": ");
  Serial.println(oledAckNow ? "OK" : "FAIL");
}

bool I2C_Read_Registers(uint8_t addr, uint8_t regAddr, uint8_t *outData, size_t len) {
  if (outData == nullptr || len == 0) {
    return false;
  }

  Wire.beginTransmission(addr);
  Wire.write(regAddr);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  const size_t requested = Wire.requestFrom(static_cast<int>(addr), static_cast<int>(len));
  if (requested != len) {
    return false;
  }

  for (size_t i = 0; i < len && Wire.available(); i++) {
    outData[i] = static_cast<uint8_t>(Wire.read());
  }
  return true;
}

uint8_t BCD_To_Dec(uint8_t value) {
  return static_cast<uint8_t>(((value >> 4) * 10) + (value & 0x0F));
}

bool RTC_Read_Time_String(char *outClock, size_t outSize) {
  if (outClock == nullptr || outSize < 9) {
    return false;
  }

  uint8_t raw[3] = {0};
  if (!I2C_Read_Registers(DS3231_I2C_ADDR, 0x00, raw, sizeof(raw))) {
    return false;
  }

  const uint8_t ss = BCD_To_Dec(raw[0] & 0x7F);
  const uint8_t mm = BCD_To_Dec(raw[1] & 0x7F);
  const uint8_t hh = BCD_To_Dec(raw[2] & 0x3F);
  if (ss > 59 || mm > 59 || hh > 23) {
    return false;
  }

  snprintf(outClock, outSize, "%02u:%02u:%02u", hh, mm, ss);
  return true;
}

void Poll_RTC(uint32_t nowMs) {
  if (!ENABLE_RTC_I2C) {
    return;
  }
  if (gLastRtcPollMs != 0 && (nowMs - gLastRtcPollMs) < 500) {
    return;
  }
  gLastRtcPollMs = nowMs;

  char rtcClock[9] = {0};
  if (RTC_Read_Time_String(rtcClock, sizeof(rtcClock))) {
    gRtcDetected = true;
    strncpy(gRtcClockHHMMSS, rtcClock, sizeof(gRtcClockHHMMSS) - 1);
    gRtcClockHHMMSS[sizeof(gRtcClockHHMMSS) - 1] = '\0';
  }
}
