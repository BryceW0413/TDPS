#pragma once

void Update_Comm_Status_LED(uint32_t nowMs) {
  if (!ENABLE_COMM_STATUS_LED) {
    return;
  }
#ifdef LED_BUILTIN
  static uint32_t lastToggleMs = 0;
  static bool ledLevel = false;
  if (hasValidIrData) {
    digitalWrite(LED_BUILTIN, HIGH);
    return;
  }
  if ((nowMs - lastToggleMs) >= COMM_LED_BLINK_MS) {
    lastToggleMs = nowMs;
    ledLevel = !ledLevel;
    digitalWrite(LED_BUILTIN, ledLevel ? HIGH : LOW);
  }
#endif
}

void Poll_Debug_Command() {
  if (!(ENABLE_DEBUG_PRINT || ENABLE_I2C_SCAN_SERIAL_DEBUG)) {
    return;
  }
  while (Serial.available() > 0) {
    const int c = Serial.read();
    if (c == 'I' || c == 'i') {
      Serial.println("Manual I2C scan requested.");
      Print_I2C_Scan_Result();
    }
  }
}

void Handle_Lost_Line_Base(uint32_t nowMs, int16_t *speedCmd, int16_t *turnCmd) {
  if (!gLostLineActive) {
    gLostLineActive = true;
    gLostLineStartMs = nowMs;
  }

  const uint16_t lostMs = static_cast<uint16_t>(nowMs - gLostLineStartMs);
  *speedCmd = LOST_SEARCH_SPEED_STAGE1;
  *turnCmd = 0;

  if (lostMs <= LOST_HOLD_MS) {
    *speedCmd = LOST_HOLD_SPEED;
    *turnCmd = gLastLineTurnCmd;
  } else if (lostMs >= LOST_STOP_TIMEOUT_MS) {
    *speedCmd = 0;
    *turnCmd = 0;
  } else {
    int8_t searchDir = Resolve_Lost_Search_Dir_From_Raw(gLastTrackedRaw, gLastLostSearchDir);
    if (searchDir == 0) {
      searchDir = (gLastLineErr < 0) ? -1 : 1;
    }
    int16_t turnMagnitude = LOST_SEARCH_TURN_STAGE1;
    *speedCmd = LOST_SEARCH_SPEED_STAGE1;
    if (lostMs >= LOST_STAGE3_MS) {
      turnMagnitude = LOST_SEARCH_TURN_STAGE3;
      *speedCmd = LOST_SEARCH_SPEED_STAGE3;
    } else if (lostMs >= LOST_STAGE2_MS) {
      turnMagnitude = LOST_SEARCH_TURN_STAGE2;
      *speedCmd = LOST_SEARCH_SPEED_STAGE2;
    }
    *turnCmd = static_cast<int16_t>(searchDir * turnMagnitude);
  }

  Debug_Print_LostLine(lostMs, *speedCmd, *turnCmd);
}

void Update_Line_Counts(uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4,
                        uint8_t x5, uint8_t x6, uint8_t x7, uint8_t x8) {
  const uint8_t leftCount = Sensor_IsOnLine(x1) + Sensor_IsOnLine(x2) +
                            Sensor_IsOnLine(x3) + Sensor_IsOnLine(x4);
  const uint8_t rightCount = Sensor_IsOnLine(x5) + Sensor_IsOnLine(x6) +
                             Sensor_IsOnLine(x7) + Sensor_IsOnLine(x8);
  gCurrentLeftSideCount = leftCount;
  gCurrentRightSideCount = rightCount;
  gCurrentLineCount = static_cast<uint8_t>(leftCount + rightCount);
}

void LineWalking() {
  static int8_t err = 0;
  const uint32_t now = millis();

  const uint8_t x1 = IR_Data_number[0];
  const uint8_t x2 = IR_Data_number[1];
  const uint8_t x3 = IR_Data_number[2];
  const uint8_t x4 = IR_Data_number[3];
  const uint8_t x5 = IR_Data_number[4];
  const uint8_t x6 = IR_Data_number[5];
  const uint8_t x7 = IR_Data_number[6];
  const uint8_t x8 = IR_Data_number[7];

  Update_Line_Counts(x1, x2, x3, x4, x5, x6, x7, x8);

  int16_t speedCmd = IRR_SPEED;
  int16_t turnCmd = 0;
  uint8_t trackMode = TRACK_MODE_TRACK;

  if (Is_All_White_Line(x1, x2, x3, x4, x5, x6, x7, x8)) {
    PID_IR_Reset();
    trackMode = TRACK_MODE_LOST;
    Handle_Lost_Line_Base(now, &speedCmd, &turnCmd);
  } else {
    if (gLostLineActive) {
      gLostLineActive = false;
      PID_IR_Reset();
    }

    if (x1 == 0 && x2 == 0 && x3 == 0 && x4 == 0 && x5 == 0 && x6 == 1 && x7 == 1 &&
        x8 == 1) {
      err = -15;
      delay(100);
    } else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 0 && x6 == 0 &&
               x7 == 0 && x8 == 0) {
      err = 15;
      delay(100);
    } else if (x1 == 0 && x2 == 0 && x7 == 0 && x8 == 0) {
      err = 0;
      if (trun_flag == 1) {
        trun_flag = 0;
      }
    } else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 1 && x6 == 1 &&
               x7 == 1 && x8 == 1) {
      err = -1;
    } else if (x1 == 1 && x2 == 1 && x3 == 0 && x4 == 0 && x5 == 1 && x6 == 1 &&
               x7 == 1 && x8 == 1) {
      err = -2;
    } else if (x1 == 1 && x2 == 0 && x3 == 0 && x4 == 1 && x5 == 1 && x6 == 1 &&
               x7 == 1 && x8 == 1) {
      err = -8;
    } else if (x1 == 0 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 1 && x6 == 1 &&
               x7 == 1 && x8 == 1) {
      err = -10;
    } else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 0 && x6 == 1 &&
               x7 == 1 && x8 == 1) {
      err = 1;
    } else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 0 && x6 == 0 &&
               x7 == 1 && x8 == 1) {
      err = 2;
    } else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 1 && x6 == 0 &&
               x7 == 0 && x8 == 1) {
      err = 8;
    } else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 1 && x6 == 1 &&
               x7 == 1 && x8 == 0) {
      err = 10;
    } else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 0 && x6 == 1 &&
               x7 == 1 && x8 == 1) {
      err = 0;
    }

    const int rawPidTurn = static_cast<int>(PID_IR_Calc(err));
    pid_output_IRR =
        constrain(rawPidTurn, -TRACK_TURN_CMD_LIMIT, TRACK_TURN_CMD_LIMIT);
    if ((ENABLE_DEBUG_PRINT || ENABLE_LINE_TRACK_SERIAL_DEBUG) &&
        rawPidTurn != pid_output_IRR) {
      static uint32_t lastClampPrintMs = 0;
      if ((now - lastClampPrintMs) >= 200) {
        lastClampPrintMs = now;
        Serial.print("Track turn clamped raw=");
        Serial.print(rawPidTurn);
        Serial.print(" applied=");
        Serial.println(pid_output_IRR);
      }
    }
    gLastLineErr = err;
    gLastLineTurnCmd = static_cast<int16_t>(pid_output_IRR);
    Update_Last_Lost_Search_State(err);
    speedCmd = IRR_SPEED;
    turnCmd = static_cast<int16_t>(pid_output_IRR);
    Debug_Print_LineState(err);
  }

  Navigator_Poll_Node10_Decision(now);
  Apply_Navigator_Override(now, &speedCmd, &turnCmd, &trackMode);

  Motion_Car_Control(speedCmd, 0, TURN_SIGN * turnCmd);
  gLastTrackMode = trackMode;
}
