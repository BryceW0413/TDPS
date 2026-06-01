#pragma once

// USB serial debug commands.

void Poll_Debug_Command() {
  if (!(ENABLE_DEBUG_PRINT || ENABLE_I2C_SCAN_SERIAL_DEBUG)) {
    return;
  }
  while (Serial.available() > 0) {
    const int c = Serial.read();
    if (c == 'R' || c == 'r') {
      gOfftrackLatched = false;
      gNoLineStartMs = 0;
      gNoLineTiming = false;
      PID_IR_Reset();
      if (ENABLE_DEBUG_PRINT) {
        Serial.println("Manual resume: off-track latch cleared.");
      }
    } else if (c == 'I' || c == 'i') {
      Serial.println("Manual I2C scan requested.");
      Print_I2C_Scan_Result(true);
      Print_I2C_Ping_Status();
    }
  }
}

int8_t Resolve_Lost_Recover_Dir(int8_t lastSeenLineDir,
                                int16_t lastErrX100,
                                int16_t lastTurnCmd) {
  if (lastSeenLineDir < 0) {
    return -1;
  }
  if (lastSeenLineDir > 0) {
    return 1;
  }
  if (lastErrX100 < 0) {
    return -1;
  }
  if (lastErrX100 > 0) {
    return 1;
  }
  if (lastTurnCmd < 0) {
    return -1;
  }
  if (lastTurnCmd > 0) {
    return 1;
  }
  return 1;
}
