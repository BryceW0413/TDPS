#pragma once

// Line-following mode helpers, debug reporting, and main line-walking control loop.

void LineFollow_SetMode(LineFollowMode mode) {
  gLineMode = mode;
  gLastVz = (mode == MODE_RIGHT) ? VZ_SEARCH_RIGHT : VZ_SEARCH_LEFT;
}

void Debug_LineReport(const char *state,
                      uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4,
                      uint8_t x5, uint8_t x6, uint8_t x7, uint8_t x8,
                      int leftCount,
                      int rightCount,
                      bool holdActive,
                      int16_t vzCmd,
                      uint8_t lineMode) {
  if (!ENABLE_LINE_TRACK_SERIAL_DEBUG) {
    return;
  }

  static uint32_t lastPrintMs = 0;
  const uint32_t now = millis();
  if (now - lastPrintMs < LINE_DEBUG_PRINT_MS) {
    return;
  }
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
  Serial.print(" state:");
  Serial.print(state);
  Serial.print(" left/right:");
  Serial.print(leftCount);
  Serial.print("/");
  Serial.print(rightCount);
  Serial.print(" hold:");
  Serial.print(holdActive ? 1 : 0);
  Serial.print(" mode:");
  Serial.print(gLineMode == MODE_RIGHT ? "RIGHT" : "LEFT");
  Serial.print(" vz:");
  Serial.print(vzCmd);
  Serial.print(" frame:");
  Serial.print(gIrFrameCount);
  Serial.print(" track:");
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

void LineWalking() {
  const uint32_t now = millis();

  const uint8_t x1 = IR_Data_number[0];
  const uint8_t x2 = IR_Data_number[1];
  const uint8_t x3 = IR_Data_number[2];
  const uint8_t x4 = IR_Data_number[3];
  const uint8_t x5 = IR_Data_number[4];
  const uint8_t x6 = IR_Data_number[5];
  const uint8_t x7 = IR_Data_number[6];
  const uint8_t x8 = IR_Data_number[7];
  const int leftCount = Sensor_IsOnLine(x1) + Sensor_IsOnLine(x2) +
                        Sensor_IsOnLine(x3) + Sensor_IsOnLine(x4);
  const int rightCount = Sensor_IsOnLine(x5) + Sensor_IsOnLine(x6) +
                         Sensor_IsOnLine(x7) + Sensor_IsOnLine(x8);
  const int lineCount = leftCount + rightCount;
  const bool allWhite = (lineCount == 0);
  int8_t refErr = 0;
  const bool refMatched = !allWhite && Reference_Line_Error(x1, x2, x3, x4, x5, x6, x7, x8, &refErr);
  const int16_t errX100 =
      allWhite ? 0 : Compute_Fallback_Line_Error_X100(x1, x2, x3, x4, x5, x6, x7, x8);
  const int16_t absErrX100 = abs(errX100);
  const bool centerCoreOn = Sensor_IsOnLine(x4) && Sensor_IsOnLine(x5);
  const int16_t vzSearch = (gLineMode == MODE_RIGHT) ? VZ_SEARCH_RIGHT : VZ_SEARCH_LEFT;
  const int16_t vzTurn = (gLineMode == MODE_RIGHT) ? VZ_TURN_RIGHT : VZ_TURN_LEFT;

  gCurrentLineCount = static_cast<uint8_t>(lineCount);
  gCurrentLeftSideCount = static_cast<uint8_t>(leftCount);
  gCurrentRightSideCount = static_cast<uint8_t>(rightCount);
  gNoLineTiming = allWhite;

  if (lineCount > 4) {
    if (gLineMode == MODE_LEFT && leftCount > rightCount) {
      gTurnUntilFrame = gIrFrameCount + TURN_HOLD;
    }
    if (gLineMode == MODE_RIGHT && rightCount > leftCount) {
      gTurnUntilFrame = gIrFrameCount + TURN_HOLD;
    }
  }

  bool holdActive = (gIrFrameCount < gTurnUntilFrame);
  if (holdActive) {
    const int diff = leftCount - rightCount;
    if (gLineMode == MODE_LEFT && diff >= 2) {
      gTurnUntilFrame = gIrFrameCount + TURN_HOLD;
    }
    if (gLineMode == MODE_RIGHT && (-diff) >= 2) {
      gTurnUntilFrame = gIrFrameCount + TURN_HOLD;
    }
    holdActive = (gIrFrameCount < gTurnUntilFrame);
  }

  int16_t speedCmd = IRR_SPEED;
  int16_t turnCmd = 0;
  uint8_t lineMode = TRACK_MODE_TRACK;

  if (lineCount > 4 && leftCount == rightCount) {
    Motion_Car_Control(IRR_SPEED, 0, 0);
    delay(40);
    if (IR_INPUT_MODE == 0) {
      Read_IR_I2C_Data();
    } else {
      Read_IR_UART_Data();
    }
    const bool middleStillOnLine =
        Sensor_IsOnLine(IR_Data_number[3]) && Sensor_IsOnLine(IR_Data_number[4]);
    if (middleStillOnLine) {
      PID_IR_Prime(0.0f);
      gLastVz = 0;
      speedCmd = IRR_SPEED;
      turnCmd = 0;
      lineMode = TRACK_MODE_TRACK;
      Navigator_Poll_Obstacle_Decision(now);
      Apply_Navigator_Override(now, &speedCmd, &turnCmd, &lineMode);
      pid_output_IRR = turnCmd;
      Motion_Car_Control(speedCmd, 0, TURN_SIGN * turnCmd);
      gLastAppliedSpeedCmd = speedCmd;
      gLastAppliedTurnCmd = turnCmd;
      gLastTrackMode = lineMode;
      Display_Set_Line_Hud_State("STRAIGHT");
      Debug_LineReport("CROSS", x1, x2, x3, x4, x5, x6, x7, x8,
                       leftCount, rightCount, holdActive, turnCmd, lineMode);
    } else {
      PID_IR_Reset();
      gLastVz = vzSearch;
      speedCmd = IRR_SPEED;
      turnCmd = vzSearch;
      lineMode = TRACK_MODE_TRACK;
      Navigator_Poll_Obstacle_Decision(now);
      Apply_Navigator_Override(now, &speedCmd, &turnCmd, &lineMode);
      pid_output_IRR = turnCmd;
      Motion_Car_Control(speedCmd, 0, TURN_SIGN * turnCmd);
      gLastAppliedSpeedCmd = speedCmd;
      gLastAppliedTurnCmd = turnCmd;
      gLastTrackMode = lineMode;
      Display_Set_Line_Hud_State(turnCmd <= 0 ? "LEFT" : "RIGHT");
      Debug_LineReport("TJUNC", x1, x2, x3, x4, x5, x6, x7, x8,
                       leftCount, rightCount, holdActive, turnCmd, lineMode);
    }
    return;
  }

  if (centerCoreOn && lineCount <= 4 && !holdActive &&
      absErrX100 <= STRAIGHT_CENTER_LOCK_ERR_X100) {
    PID_IR_Prime(0.0f);
    gLastVz = 0;
    speedCmd = IRR_SPEED;
    turnCmd = 0;
    lineMode = TRACK_MODE_TRACK;
    Navigator_Poll_Obstacle_Decision(now);
    Apply_Navigator_Override(now, &speedCmd, &turnCmd, &lineMode);
    pid_output_IRR = turnCmd;
    Motion_Car_Control(speedCmd, 0, TURN_SIGN * turnCmd);
    gLastAppliedSpeedCmd = speedCmd;
    gLastAppliedTurnCmd = turnCmd;
    gLastTrackMode = lineMode;
    Display_Set_Line_Hud_State("STRAIGHT");
    Debug_LineReport("CENTER", x1, x2, x3, x4, x5, x6, x7, x8,
                     leftCount, rightCount, holdActive, turnCmd, lineMode);
    return;
  }

  if (allWhite) {
    lineMode = TRACK_MODE_LOST;
    PID_IR_Reset();
    if (gLastVz == 0) {
      gLastVz = vzSearch;
    }
    speedCmd = LOST_SPEED;
    turnCmd = static_cast<int16_t>(constrain(gLastVz, -LOST_TURN_CMD_CAP, LOST_TURN_CMD_CAP));
    turnCmd = Limit_Turn_For_Forward_Motion(speedCmd, turnCmd, LOST_MIN_INNER_WHEEL_CMD);
    Navigator_Poll_Obstacle_Decision(now);
    Apply_Navigator_Override(now, &speedCmd, &turnCmd, &lineMode);
    pid_output_IRR = turnCmd;
    Motion_Car_Control(speedCmd, 0, TURN_SIGN * turnCmd);
    gLastAppliedSpeedCmd = speedCmd;
    gLastAppliedTurnCmd = turnCmd;
    gLastTrackMode = lineMode;
    Display_Set_Line_Hud_State("LOST");
    Debug_LineReport("LOST", x1, x2, x3, x4, x5, x6, x7, x8,
                     leftCount, rightCount, holdActive, turnCmd, lineMode);
    return;
  }

  if (holdActive) {
    turnCmd = static_cast<int16_t>((rightCount - leftCount) * VZ_PER_ERR);
    turnCmd = static_cast<int16_t>(constrain(turnCmd, -CURVE_TURN_CMD_MIN, CURVE_TURN_CMD_MIN));
    if (gLineMode == MODE_LEFT && turnCmd > vzTurn) {
      turnCmd = static_cast<int16_t>(constrain(vzTurn, -CURVE_TURN_CMD_MIN, CURVE_TURN_CMD_MIN));
    }
    if (gLineMode == MODE_RIGHT && turnCmd < vzTurn) {
      turnCmd = static_cast<int16_t>(constrain(vzTurn, -CURVE_TURN_CMD_MIN, CURVE_TURN_CMD_MIN));
    }
    PID_IR_Prime(static_cast<float>(turnCmd) / static_cast<float>(VZ_PER_ERR));
  } else {
    float pidInput = Build_Track_PID_Input(refMatched, refErr, errX100, false);
    if (centerCoreOn && absErrX100 <= STRAIGHT_CENTER_LOCK_ERR_X100) {
      pidInput = 0.0f;
    }

    float pidTurn = PID_IR_Calc(pidInput);
    if (pidTurn > 0.0f) {
      pidTurn *= RIGHT_DEVIATION_TURN_GAIN;
    }

    int16_t turnLimit = MAX_TURN_CMD;
    if (refMatched) {
      const int absRefErr = abs(refErr);
      if (absRefErr <= 1) {
        turnLimit = CENTER_FINE_TURN_CAP;
      } else if (absRefErr <= 2) {
        turnLimit = STRAIGHT_SMALL_TURN_CAP;
      } else if (absRefErr <= 4) {
        turnLimit = STRAIGHT_MEDIUM_TURN_CAP;
      }
    } else {
      if (absErrX100 <= CENTER_FINE_ERR_X100) {
        turnLimit = CENTER_FINE_TURN_CAP;
      } else if (absErrX100 <= 350) {
        turnLimit = STRAIGHT_SMALL_TURN_CAP;
      } else if (absErrX100 <= 550) {
        turnLimit = STRAIGHT_MEDIUM_TURN_CAP;
      }
    }

    turnCmd = static_cast<int16_t>(
        constrain(static_cast<int>(lroundf(pidTurn)), -turnLimit, turnLimit));

    if (centerCoreOn && absErrX100 <= 120) {
      turnCmd = static_cast<int16_t>((turnCmd * 3) / 5);
    }

    const int16_t slewStep =
        (absErrX100 >= SPEED_DROP_HIGH_ERR_X100) ? TRACK_TURN_SLEW_STEP_FAST
                                                 : TRACK_TURN_SLEW_STEP;
    const bool zeroCrossBrake = absErrX100 <= ZERO_CROSS_DAMP_ERR_X100;
    turnCmd = Limit_Track_Turn_Slew(turnCmd, slewStep, zeroCrossBrake);
    if (zeroCrossBrake) {
      turnCmd = static_cast<int16_t>(constrain(turnCmd, -ZERO_CROSS_TURN_CAP, ZERO_CROSS_TURN_CAP));
    }
  }

  gLastVz = turnCmd;

  int16_t speedDrop = Map_Error_To_Speed_Drop(absErrX100);
  if (centerCoreOn && absErrX100 <= CENTER_FINE_ERR_X100) {
    speedDrop = static_cast<int16_t>(min(static_cast<int>(speedDrop), CENTER_FINE_SPEED_DROP_MAX));
  }
  speedCmd = static_cast<int16_t>(max(static_cast<int>(CORNER_SPEED),
                                      static_cast<int>(IRR_SPEED - speedDrop)));
  if (absErrX100 >= CURVE_SLOW_ERR_X100) {
    speedCmd = static_cast<int16_t>(min(static_cast<int>(speedCmd), CURVE_SPEED_CAP));
  }
  speedCmd = Limit_Speed_Command_Slew(speedCmd, SPEED_CMD_ACCEL_STEP, SPEED_CMD_DECEL_STEP);
  turnCmd = Limit_Turn_For_Forward_Motion(
      speedCmd, turnCmd, Resolve_Track_Min_Inner_Wheel_Cmd(lineMode, absErrX100));

  Navigator_Poll_Obstacle_Decision(now);
  Apply_Navigator_Override(now, &speedCmd, &turnCmd, &lineMode);

  pid_output_IRR = turnCmd;
  Motion_Car_Control(speedCmd, 0, TURN_SIGN * pid_output_IRR);

  gLastAppliedSpeedCmd = speedCmd;
  gLastAppliedTurnCmd = turnCmd;
  gLastTrackMode = lineMode;

  if (lineMode == TRACK_MODE_FINISH || lineMode == TRACK_MODE_OFFTRACK ||
      lineMode == TRACK_MODE_WAIT_IR || lineMode == TRACK_MODE_OBS_WAIT) {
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

  Debug_LineReport("TRACK", x1, x2, x3, x4, x5, x6, x7, x8,
                   leftCount, rightCount, holdActive, turnCmd, lineMode);
}
