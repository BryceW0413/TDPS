#pragma once

// IR tracking sensor I2C and UART input.

bool IRI2C_WriteByte(uint8_t regAddr, uint8_t value) {
  Wire.beginTransmission(IR_I2C_ADDR);
  Wire.write(regAddr);
  Wire.write(value);
  return (Wire.endTransmission() == 0);
}

bool IRI2C_ReadByte(uint8_t regAddr, uint8_t *outValue) {
  if (outValue == nullptr) {
    return false;
  }
  for (uint8_t attempt = 0; attempt < IR_I2C_READ_RETRIES; attempt++) {
    Wire.beginTransmission(IR_I2C_ADDR);
    Wire.write(regAddr);
    const uint8_t txStatus =
        static_cast<uint8_t>(Wire.endTransmission(!IR_I2C_USE_REPEATED_START));
    if (txStatus == 0) {
      const uint8_t received =
          static_cast<uint8_t>(Wire.requestFrom(static_cast<int>(IR_I2C_ADDR), 1));
      if (received == 1 && Wire.available()) {
        *outValue = static_cast<uint8_t>(Wire.read());
        return true;
      }
    }

    if (IR_I2C_USE_REPEATED_START) {
      // Fallback for modules that prefer a STOP between register select and read.
      Wire.beginTransmission(IR_I2C_ADDR);
      Wire.write(regAddr);
      if (Wire.endTransmission(true) == 0) {
        const uint8_t received =
            static_cast<uint8_t>(Wire.requestFrom(static_cast<int>(IR_I2C_ADDR), 1));
        if (received == 1 && Wire.available()) {
          *outValue = static_cast<uint8_t>(Wire.read());
          return true;
        }
      }
    }

    delayMicroseconds(250);
  }
  return false;
}

void Apply_IR_Bits(uint8_t raw) {
  lastIrRawByte = raw;
  for (uint8_t i = 0; i < IR_NUM; i++) {
    uint8_t bit = static_cast<uint8_t>((raw >> (7 - i)) & 0x01);
    if (IR_BIT_INVERT) {
      bit ^= 0x01;
    }
    IR_Data_number[i] = bit;
  }
  hasValidIrData = true;
  lastIrDataMs = millis();
  gIrFrameCount++;
  if (IR_INPUT_MODE == 0) {
    irI2cReadOkCount++;
  } else {
    irUartReadOkCount++;
  }
}

bool Read_IR_I2C_Data() {
  uint8_t raw = 0xFF;
  if (!IRI2C_ReadByte(IR_I2C_DIGITAL_REG, &raw)) {
    irI2cReadFailCount++;
    return false;
  }
  Apply_IR_Bits(raw);
  return true;
}

void Print_IR_Status_Debug(uint32_t nowMs) {
  if (!ENABLE_IR_STATUS_SERIAL_DEBUG) {
    return;
  }

  static uint32_t lastPrintMs = 0;
  if ((nowMs - lastPrintMs) < IR_STATUS_PRINT_MS) {
    return;
  }
  lastPrintMs = nowMs;

  Serial.print("IR raw:0x");
  if (lastIrRawByte < 0x10) {
    Serial.print('0');
  }
  Serial.print(lastIrRawByte, HEX);
  Serial.print(" bits:");
  for (uint8_t i = 0; i < IR_NUM; i++) {
    Serial.print(static_cast<int>(IR_Data_number[i]));
  }
  Serial.print(" ok/fail:");
  if (IR_INPUT_MODE == 0) {
    Serial.print(irI2cReadOkCount);
    Serial.print("/");
    Serial.print(irI2cReadFailCount);
  } else {
    Serial.print(irUartReadOkCount);
    Serial.print("/");
    Serial.print(irUartReadFailCount);
  }
  Serial.print(" age:");
  Serial.println(hasValidIrData ? static_cast<unsigned long>(nowMs - lastIrDataMs) : 9999UL);
}

bool Parse_IR_D_Frame(const char *frame, uint8_t *outRaw) {
  if (frame == nullptr || outRaw == nullptr) {
    return false;
  }

  int x1, x2, x3, x4, x5, x6, x7, x8;
  const int matched = sscanf(
      frame,
      "$D,x1:%d,x2:%d,x3:%d,x4:%d,x5:%d,x6:%d,x7:%d,x8:%d#",
      &x1, &x2, &x3, &x4, &x5, &x6, &x7, &x8);
  if (matched != 8) {
    return false;
  }

  const int vals[IR_NUM] = {x1, x2, x3, x4, x5, x6, x7, x8};
  uint8_t raw = 0;
  for (uint8_t i = 0; i < IR_NUM; i++) {
    if (vals[i] != 0 && vals[i] != 1) {
      return false;
    }
    raw |= static_cast<uint8_t>((vals[i] & 0x01) << (7 - i));
  }
  *outRaw = raw;
  return true;
}

// Compatible with both:
// 1) one raw byte bitmask per frame
// 2) ASCII "01011010" style frames
// 3) Text frame "$D,x1:0,...,x8:1#"
bool Read_IR_UART_Data() {
  bool gotNewData = false;
  static uint8_t asciiBits[IR_NUM] = {0};
  static uint8_t asciiCount = 0;
  static bool inFrame = false;
  static char frameBuf[96] = {0};
  static uint8_t frameLen = 0;

  while (IRSerial.available() > 0) {
    const uint8_t ch = static_cast<uint8_t>(IRSerial.read());
    irUartByteCount++;

    if (ch == '$') {
      inFrame = true;
      frameLen = 0;
      frameBuf[frameLen++] = static_cast<char>(ch);
      continue;
    }

    if (inFrame) {
      if (frameLen < sizeof(frameBuf) - 1) {
        frameBuf[frameLen++] = static_cast<char>(ch);
      } else {
        inFrame = false;
        frameLen = 0;
        irFrameParseFailCount++;
        continue;
      }

      if (ch == '#') {
        frameBuf[frameLen] = '\0';
        inFrame = false;
        uint8_t raw = 0;
        if (Parse_IR_D_Frame(frameBuf, &raw)) {
          if (ENABLE_IR_FRAME_DEBUG_PRINT && ENABLE_DEBUG_PRINT) {
            Serial.print("RAW:");
            Serial.println(frameBuf);
          }
          Apply_IR_Bits(raw);
          gotNewData = true;
        } else {
          irFrameParseFailCount++;
        }
        frameLen = 0;
      }
      continue;
    }

    const bool isAsciiBit = (ch == '0' || ch == '1');
    const bool useAscii =
        (IR_UART_DECODE_MODE == 1) || (IR_UART_DECODE_MODE == 2 && isAsciiBit);

    if (useAscii && isAsciiBit) {
      if (asciiCount < IR_NUM) {
        asciiBits[asciiCount++] = static_cast<uint8_t>(ch - '0');
      } else {
        asciiCount = 0;
      }
      if (asciiCount == IR_NUM) {
        uint8_t raw = 0;
        for (uint8_t i = 0; i < IR_NUM; i++) {
          raw |= static_cast<uint8_t>((asciiBits[i] & 0x01) << (7 - i));
        }
        Apply_IR_Bits(raw);
        gotNewData = true;
        asciiCount = 0;
      }
      continue;
    }

    if (useAscii && (ch == '\r' || ch == '\n' || ch == ' ' || ch == '\t')) {
      continue;
    }

    if (IR_UART_DECODE_MODE == 1) {
      continue;
    }

    asciiCount = 0;
    Apply_IR_Bits(ch);
    gotNewData = true;
  }

  if (!gotNewData) {
    irUartReadFailCount++;
  }
  return gotNewData;
}
