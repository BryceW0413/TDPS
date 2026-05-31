#pragma once

// Main line-walking control loop.

void LineWalking() {
  static int8_t lostRecoverDir = 1;
  static int8_t lastSeenLineDir = 0;
  static int8_t lastErr = 0;
  static int16_t lastTrackErrX100 = 0;

  const uint32_t now = millis();

  const uint8_t x1 = IR_Data_number[0];
  const uint8_t x2 = IR_Data_number[1];
  const uint8_t x3 = IR_Data_number[2];
  const uint8_t x4 = IR_Data_number[3];
  const uint8_t x5 = IR_Data_number[4];
  const uint8_t x6 = IR_Data_number[5];
  const uint8_t x7 = IR_Data_number[6];
  const uint8_t x8 = IR_Data_number[7];
  const bool rawAllZero = (lastIrRawByte == 0x00);
  const bool rawAllOne = (lastIrRawByte == 0xFF);

  uint8_t lineCount = 0;
  lineCount = Sensor_IsOnLine(x1) + Sensor_IsOnLine(x2) + Sensor_IsOnLine(x3) + Sensor_IsOnLine(x4) +
              Sensor_IsOnLine(x5) + Sensor_IsOnLine(x6) + Sensor_IsOnLine(x7) + Sensor_IsOnLine(x8);

  const uint8_t leftSideCount = Sensor_IsOnLine(x1) + Sensor_IsOnLine(x2) +
                                Sensor_IsOnLine(x3) + Sensor_IsOnLine(x4);
  const uint8_t rightSideCount = Sensor_IsOnLine(x5) + Sensor_IsOnLine(x6) +
                                 Sensor_IsOnLine(x7) + Sensor_IsOnLine(x8);
  const uint8_t centerCount = Sensor_IsOnLine(x3) + Sensor_IsOnLine(x4) +
                              Sensor_IsOnLine(x5) + Sensor_IsOnLine(x6);
  gCurrentLineCount = lineCount;
  gCurrentLeftSideCount = leftSideCount;
  gCurrentRightSideCount = rightSideCount;

  const bool uniformSaturated = rawAllZero || rawAllOne;
  const bool lineReliable = (lineCount > 0) && !uniformSaturated;

  int8_t err = lastErr;
  int16_t errX100 = static_cast<int16_t>(lastErr) * 100;
  bool refMatched = false;
  if (lineReliable) {
    int8_t refErr = 0;
    refMatched = Reference_Line_Error(x1, x2, x3, x4, x5, x6, x7, x8, &refErr);
    if (refMatched) {
      err = refErr;
      errX100 = static_cast<int16_t>(err) * 100;
    } else {
      errX100 = Compute_Fallback_Line_Error_X100(x1, x2, x3, x4, x5, x6, x7, x8);
      const int16_t roundedErr =
          (errX100 >= 0) ? static_cast<int16_t>((errX100 + 50) / 100)
                         : static_cast<int16_t>((errX100 - 50) / 100);
      err = static_cast<int8_t>(constrain(roundedErr, -15, 15));
    }
    if (leftSideCount > rightSideCount) {
      lastSeenLineDir = -1;
    } else if (rightSideCount > leftSideCount) {
      lastSeenLineDir = 1;
    } else if (errX100 < 0) {
      lastSeenLineDir = -1;
    } else if (errX100 > 0) {
      lastSeenLineDir = 1;
    }
    lastErr = err;
  }

  int16_t speedCmd = IRR_SPEED;
  int16_t turnCmd = 0;
  uint8_t lineMode = TRACK_MODE_TRACK;

  if (!lineReliable) {
    lineMode = TRACK_MODE_LOST;

    const bool allowPrestartLostForward =
        ENABLE_PRESTART_FORWARD && !gRaceStarted &&
        ((now - gControlStartMs) < PRESTART_LOST_FORWARD_MS);
    if (allowPrestartLostForward) {
      speedCmd = PRESTART_FORWARD_SPEED;
      turnCmd = 0;
      lineMode = TRACK_MODE_PRESTART;
      PID_IR_Reset();
    } else {
      lostRecoverDir =
          Resolve_Lost_Recover_Dir(lastSeenLineDir, static_cast<int16_t>(lastErr) * 100, gLastAppliedTurnCmd);
      speedCmd = uniformSaturated ? LOST_UNIFORM_SPEED : LOST_SPEED;
      turnCmd = static_cast<int16_t>(
          lostRecoverDir * (uniformSaturated ? LOST_UNIFORM_TURN_CMD : LOST_TURN_CMD));
      PID_IR_Reset();
    }
  } else {
    gNoLineTiming = false;
    const bool centerLocked = (centerCount >= 2 && leftSideCount <= 2 && rightSideCount <= 2);
    if (centerLocked && abs(errX100) <= STRAIGHT_CENTER_LOCK_ERR_X100) {
      errX100 = 0;
      err = 0;
    }

    const int16_t absErrX100 = abs(errX100);
    const bool curveMode =
        (absErrX100 >= CURVE_SLOW_ERR_X100) ||
        (centerCount == 0 && (leftSideCount >= 2 || rightSideCount >= 2)) ||
        ((x1 == 0 && x2 == 0 && x3 == 0 && x4 == 0 && x5 == 0) ||
         (x4 == 0 && x5 == 0 && x6 == 0 && x7 == 0 && x8 == 0));
    const int16_t speedDrop =
        curveMode ? (IRR_SPEED - CURVE_SPEED_CAP)
                  : constrain(absErrX100 / PD_SPEED_DROP_DIV, 0, PD_SPEED_DROP_MAX);
    speedCmd = static_cast<int16_t>(IRR_SPEED - speedDrop);
    speedCmd = constrain(speedCmd, CORNER_SPEED, IRR_SPEED);

    const float pidInput = refMatched ? static_cast<float>(err)
                                      : (static_cast<float>(errX100) / 100.0f);
    const float pidTurn = PID_IR_Calc(pidInput);
    int16_t turnLimit = MAX_TURN_CMD;
    if (curveMode) {
      turnLimit = max(turnLimit, static_cast<int16_t>(CURVE_TURN_CMD_MIN));
    }
    turnCmd = static_cast<int16_t>(constrain(static_cast<int>(pidTurn), -turnLimit, turnLimit));
    if (!curveMode && centerCount >= 2 && absErrX100 <= 200) {
      turnCmd = static_cast<int16_t>((turnCmd * 2) / 3);
    }
    const bool zeroCrossDamp =
        !curveMode &&
        (absErrX100 <= ZERO_CROSS_DAMP_ERR_X100) &&
        ((lastTrackErrX100 < 0 && errX100 > 0) || (lastTrackErrX100 > 0 && errX100 < 0));
    if (zeroCrossDamp) {
      turnCmd = constrain(turnCmd, -ZERO_CROSS_TURN_CAP, ZERO_CROSS_TURN_CAP);
    }
    turnCmd = Limit_Track_Turn_Slew(turnCmd,
                                    curveMode ? CURVE_TURN_SLEW_STEP : TRACK_TURN_SLEW_STEP,
                                    zeroCrossDamp);
    lastTrackErrX100 = errX100;
  }

  Navigator_Poll_Obstacle_Decision(now);
  Apply_Navigator_Override(now, &speedCmd, &turnCmd, &lineMode);

  int16_t appliedSpeedCmd = speedCmd;
  if (ENABLE_STARTUP_SOFT_SPEED && (now - gControlStartMs) < STARTUP_SOFT_MS) {
    appliedSpeedCmd = constrain(appliedSpeedCmd, -STARTUP_SOFT_SPEED, STARTUP_SOFT_SPEED);
  }

  pid_output_IRR = turnCmd;
  Motion_Car_Control(appliedSpeedCmd, 0, TURN_SIGN * pid_output_IRR);

  gLastAppliedSpeedCmd = appliedSpeedCmd;
  gLastAppliedTurnCmd = turnCmd;
  gLastTrackMode = lineMode;

  if (lineMode == TRACK_MODE_FINISH || lineMode == TRACK_MODE_OFFTRACK ||
      lineMode == TRACK_MODE_WAIT_IR) {
    Display_Set_Line_Hud_State("STOP");
  } else if (lineMode == TRACK_MODE_OBS_WAIT) {
    Display_Set_Line_Hud_State("STOP");
  } else if (lineMode == TRACK_MODE_LOST) {
    Display_Set_Line_Hud_State("LOST");
  } else if (turnCmd <= -220) {
    Display_Set_Line_Hud_State("LEFT");
  } else if (turnCmd >= 220) {
    Display_Set_Line_Hud_State("RIGHT");
  } else {
    Display_Set_Line_Hud_State("STRAIGHT");
  }

  if (ENABLE_DEBUG_PRINT || ENABLE_LINE_TRACK_SERIAL_DEBUG) {
    static uint32_t lastPrintMs = 0;
    if (now - lastPrintMs >= LINE_DEBUG_PRINT_MS) {
      lastPrintMs = now;
      Serial.print("IR:");
      Serial.print(static_cast<int>(x1));
      Serial.print(static_cast<int>(x2));
      Serial.print(static_cast<int>(x3));
      Serial.print(static_cast<int>(x4));
      Serial.print(static_cast<int>(x5));
      Serial.print(static_cast<int>(x6));
      Serial.print(static_cast<int>(x7));
      Serial.print(static_cast<int>(x8));
      Serial.print(" raw:0x");
      if (lastIrRawByte < 0x10) {
        Serial.print('0');
      }
      Serial.print(lastIrRawByte, HEX);
      Serial.print(" mode:");
      switch (lineMode) {
        case TRACK_MODE_TRACK: Serial.print("TRACK"); break;
        case TRACK_MODE_LOST: Serial.print("LOST"); break;
        case TRACK_MODE_NAV: Serial.print("NAV"); break;
        case TRACK_MODE_FINISH: Serial.print("FINISH"); break;
        case TRACK_MODE_OFFTRACK: Serial.print("OFF"); break;
        case TRACK_MODE_OBS_WAIT: Serial.print("OBS"); break;
        case TRACK_MODE_WAIT_IR: Serial.print("WAIT"); break;
        case TRACK_MODE_PRESTART: Serial.print("PRE"); break;
        case TRACK_MODE_ARC: Serial.print("ARC"); break;
        default: Serial.print("?"); break;
      }
      Serial.print(" n:");
      Serial.print(lineCount);
      Serial.print(" rel:");
      Serial.print(lineReliable ? 1 : 0);
      Serial.print(" sat:");
      Serial.print(uniformSaturated ? 1 : 0);
      Serial.print(" ls/rs:");
      Serial.print(leftSideCount);
      Serial.print("/");
      Serial.print(rightSideCount);
      Serial.print(" err:");
      if (refMatched) {
        Serial.print(static_cast<int>(err));
      } else {
        Serial.print(static_cast<float>(errX100) / 100.0f, 2);
      }
      Serial.print(" src:");
      Serial.print(refMatched ? "REF" : "FB");
      Serial.print(" v:");
      Serial.print(appliedSpeedCmd);
      if (gVisionEnabled) {
        Serial.print(" ve:");
        Serial.print(gLastVisionEvent);
        Serial.print("@");
        Serial.print(gLastVisionConf);
        Serial.print(" nidx:");
        Serial.print(gLastVisionNodeIdx);
        Serial.print(" rtc:");
        Serial.print(gRtcClockHHMMSS);
      }
      Serial.print(" rs:");
      Serial.print(gRaceStarted ? 1 : 0);
      Serial.print(" lf:");
      Serial.print(gLoraSentCount);
      Serial.print(" pid:");
      Serial.println(pid_output_IRR);
    }
  }
}
