#pragma once

bool I2C_Read_Registers(uint8_t addr, uint8_t regAddr, uint8_t *outData, size_t len) {
  if (outData == nullptr || len == 0) {
    return false;
  }

  Wire.beginTransmission(addr);
  Wire.write(regAddr);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  const size_t received = static_cast<size_t>(
      Wire.requestFrom(static_cast<int>(addr), static_cast<int>(len)));
  if (received != len) {
    return false;
  }

  for (size_t i = 0; i < len && Wire.available(); i++) {
    outData[i] = static_cast<uint8_t>(Wire.read());
  }
  return true;
}

bool I2C_Write_Registers(uint8_t addr, uint8_t regAddr, const uint8_t *data, size_t len) {
  if (data == nullptr || len == 0) {
    return false;
  }

  Wire.beginTransmission(addr);
  Wire.write(regAddr);
  for (size_t i = 0; i < len; i++) {
    Wire.write(data[i]);
  }
  return (Wire.endTransmission() == 0);
}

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
    if (Wire.endTransmission(false) == 0) {
      const uint8_t received =
          static_cast<uint8_t>(Wire.requestFrom(static_cast<int>(IR_I2C_ADDR), 1));
      if (received == 1 && Wire.available()) {
        *outValue = static_cast<uint8_t>(Wire.read());
        return true;
      }
    }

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
  irI2cReadOkCount++;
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

void PID_IR_Reset() {
  gPidIrErrorLast = 0;
  gPidIrIntegral = 0.0f;
}

float PID_IR_Calc(int8_t actual_value) {
  const int8_t error = actual_value;
  gPidIrIntegral += error;

  const float turnCmd = error * IRTrack_Trun_KP +
                        IRTrack_Trun_KI * gPidIrIntegral +
                        (error - gPidIrErrorLast) * IRTrack_Trun_KD;
  gPidIrErrorLast = error;
  return turnCmd;
}

uint8_t Sensor_IsOnLine(uint8_t sensorBit) {
  if (IR_LINE_IS_ZERO) {
    return (sensorBit == 0) ? 1 : 0;
  }
  return (sensorBit != 0) ? 1 : 0;
}

bool Is_All_White_Line(uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4,
                       uint8_t x5, uint8_t x6, uint8_t x7, uint8_t x8) {
  return x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 &&
         x5 == 1 && x6 == 1 && x7 == 1 && x8 == 1;
}

uint8_t IR_Bit_From_Raw(uint8_t raw, uint8_t index) {
  if (index >= IR_NUM) {
    return 1;
  }
  uint8_t bit = static_cast<uint8_t>((raw >> (7 - index)) & 0x01);
  if (IR_BIT_INVERT) {
    bit ^= 0x01;
  }
  return bit;
}

int8_t Resolve_Lost_Search_Dir_From_Raw(uint8_t raw, int8_t fallbackDir) {
  const uint8_t x1 = IR_Bit_From_Raw(raw, 0);
  const uint8_t x2 = IR_Bit_From_Raw(raw, 1);
  const uint8_t x3 = IR_Bit_From_Raw(raw, 2);
  const uint8_t x4 = IR_Bit_From_Raw(raw, 3);
  const uint8_t x5 = IR_Bit_From_Raw(raw, 4);
  const uint8_t x6 = IR_Bit_From_Raw(raw, 5);
  const uint8_t x7 = IR_Bit_From_Raw(raw, 6);
  const uint8_t x8 = IR_Bit_From_Raw(raw, 7);

  const uint8_t leftCount = Sensor_IsOnLine(x1) + Sensor_IsOnLine(x2) +
                            Sensor_IsOnLine(x3) + Sensor_IsOnLine(x4);
  const uint8_t rightCount = Sensor_IsOnLine(x5) + Sensor_IsOnLine(x6) +
                             Sensor_IsOnLine(x7) + Sensor_IsOnLine(x8);

  if (leftCount > rightCount) {
    return -1;
  }
  if (rightCount > leftCount) {
    return 1;
  }

  if (Sensor_IsOnLine(x1) || Sensor_IsOnLine(x2) || Sensor_IsOnLine(x3)) {
    return -1;
  }
  if (Sensor_IsOnLine(x6) || Sensor_IsOnLine(x7) || Sensor_IsOnLine(x8)) {
    return 1;
  }

  return fallbackDir;
}

void Update_Last_Lost_Search_State(int8_t err) {
  gLastTrackedRaw = lastIrRawByte;

  int8_t fallbackDir = gLastLostSearchDir;
  if (err < 0) {
    fallbackDir = -1;
  } else if (err > 0) {
    fallbackDir = 1;
  } else if (gLastLineTurnCmd < 0) {
    fallbackDir = -1;
  } else if (gLastLineTurnCmd > 0) {
    fallbackDir = 1;
  }

  gLastLostSearchDir = Resolve_Lost_Search_Dir_From_Raw(gLastTrackedRaw, fallbackDir);
}

void Debug_Print_LineState(int8_t err) {
  if (!(ENABLE_DEBUG_PRINT || ENABLE_LINE_TRACK_SERIAL_DEBUG)) {
    return;
  }

  static uint32_t lastPrintMs = 0;
  const uint32_t now = millis();
  if (now - lastPrintMs < DEBUG_PRINT_MS) {
    return;
  }
  lastPrintMs = now;

  Serial.print("IR:");
  for (uint8_t i = 0; i < IR_NUM; i++) {
    Serial.print(static_cast<int>(IR_Data_number[i]));
  }
  Serial.print(" raw:0x");
  if (lastIrRawByte < 0x10) {
    Serial.print('0');
  }
  Serial.print(lastIrRawByte, HEX);
  Serial.print(" err:");
  Serial.print(static_cast<int>(err));
  Serial.print(" pid:");
  Serial.print(pid_output_IRR);
  Serial.print(" lineCnt:");
  Serial.print(gCurrentLineCount);
  Serial.print(" node:");
  Serial.println(gNavLastHandledNode);
}

void Debug_Print_LostLine(uint16_t lostMs, int16_t speedCmd, int16_t turnCmd) {
  if (!(ENABLE_DEBUG_PRINT || ENABLE_LINE_TRACK_SERIAL_DEBUG)) {
    return;
  }

  static uint32_t lastPrintMs = 0;
  const uint32_t now = millis();
  if (now - lastPrintMs < DEBUG_PRINT_MS) {
    return;
  }
  lastPrintMs = now;

  Serial.print("IR:11111111 raw:0x");
  if (lastIrRawByte < 0x10) {
    Serial.print('0');
  }
  Serial.print(lastIrRawByte, HEX);
  Serial.print(" LOST ms:");
  Serial.print(lostMs);
  Serial.print(" lastErr:");
  Serial.print(static_cast<int>(gLastLineErr));
  Serial.print(" speed:");
  Serial.print(speedCmd);
  Serial.print(" turn:");
  Serial.println(turnCmd);
}

