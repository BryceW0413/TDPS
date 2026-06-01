#pragma once

// Line-following PID, curve shaping, and sensor pattern table.

float g_ir_pid_error_last = 0.0f;
float g_ir_pid_integral = 0.0f;

void PID_IR_Reset() {
  g_ir_pid_error_last = 0.0f;
  g_ir_pid_integral = 0.0f;
}

void PID_IR_Prime(float actual_value) {
  g_ir_pid_error_last = actual_value;
  g_ir_pid_integral = 0.0f;
}

float PID_IR_Calc(float actual_value) {
  const float error = actual_value;
  g_ir_pid_integral += error;

  const float IRTrackTurn = error * IRTrack_Trun_KP +
                            IRTrack_Trun_KI * g_ir_pid_integral +
                            (error - g_ir_pid_error_last) * IRTrack_Trun_KD;
  g_ir_pid_error_last = error;
  return IRTrackTurn;
}

float Build_Track_PID_Input(bool refMatched, int8_t err, int16_t errX100, bool curveMode) {
  float pidInput = refMatched ? static_cast<float>(err)
                              : (static_cast<float>(errX100) / 100.0f);
  if (refMatched) {
    const float absErr = fabsf(pidInput);
    if (curveMode) {
      if (absErr >= 8.0f) {
        pidInput *= 0.82f;
      } else if (absErr >= 5.0f) {
        pidInput *= 0.92f;
      }
      return pidInput;
    }
    if (absErr <= 2.0f) {
      pidInput *= STRAIGHT_SMALL_ERR_GAIN;
    } else if (absErr >= 8.0f) {
      pidInput *= STRAIGHT_LARGE_ERR_GAIN;
    } else if (absErr >= 5.0f) {
      pidInput *= 0.92f;
    }
    return pidInput;
  }

  const int16_t absErrX100 = abs(errX100);
  if (curveMode) {
    if (absErrX100 >= 700) {
      pidInput *= 0.82f;
    }
    return pidInput;
  }
  if (absErrX100 <= 250) {
    pidInput *= STRAIGHT_SMALL_ERR_GAIN;
  } else if (absErrX100 >= 700) {
    pidInput *= STRAIGHT_LARGE_ERR_GAIN;
  } else if (absErrX100 >= 450) {
    pidInput *= 0.92f;
  }
  return pidInput;
}

int16_t Map_Error_To_Speed_Drop(int16_t absErrX100) {
  if (absErrX100 <= SPEED_DROP_START_ERR_X100) {
    return 0;
  }
  if (absErrX100 <= SPEED_DROP_MID_ERR_X100) {
    const int32_t num = static_cast<int32_t>(absErrX100 - SPEED_DROP_START_ERR_X100) *
                        SPEED_DROP_MID_CMD;
    const int32_t den = SPEED_DROP_MID_ERR_X100 - SPEED_DROP_START_ERR_X100;
    return static_cast<int16_t>(num / den);
  }
  if (absErrX100 <= SPEED_DROP_HIGH_ERR_X100) {
    const int32_t num = static_cast<int32_t>(absErrX100 - SPEED_DROP_MID_ERR_X100) *
                        (SPEED_DROP_HIGH_CMD - SPEED_DROP_MID_CMD);
    const int32_t den = SPEED_DROP_HIGH_ERR_X100 - SPEED_DROP_MID_ERR_X100;
    return static_cast<int16_t>(SPEED_DROP_MID_CMD + (num / den));
  }
  if (absErrX100 <= SPEED_DROP_MAX_ERR_X100) {
    const int32_t num = static_cast<int32_t>(absErrX100 - SPEED_DROP_HIGH_ERR_X100) *
                        (PD_SPEED_DROP_MAX - SPEED_DROP_HIGH_CMD);
    const int32_t den = SPEED_DROP_MAX_ERR_X100 - SPEED_DROP_HIGH_ERR_X100;
    return static_cast<int16_t>(SPEED_DROP_HIGH_CMD + (num / den));
  }
  return PD_SPEED_DROP_MAX;
}

bool Reference_Line_Error(uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4,
                          uint8_t x5, uint8_t x6, uint8_t x7, uint8_t x8,
                          int8_t *outErr) {
  if (outErr == nullptr) {
    return false;
  }

  // Reference project pattern table:
  // sensor bit 0 means line detected, 1 means white background.
  if (x1 == 0 && x2 == 0 && x3 == 0 && x4 == 0 && x5 == 0 && x6 == 1 && x7 == 1 && x8 == 1) {
    *outErr = -15;
    return true;
  }
  if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 0 && x6 == 0 && x7 == 0 &&
      x8 == 0) {
    *outErr = 15;
    return true;
  }
  if (x1 == 0 && x2 == 0 && x7 == 0 && x8 == 0) {
    *outErr = 0;
    return true;
  }
  if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 1 && x6 == 1 && x7 == 1 &&
      x8 == 1) {
    *outErr = -1;
    return true;
  }
  if (x1 == 1 && x2 == 1 && x3 == 0 && x4 == 0 && x5 == 1 && x6 == 1 && x7 == 1 &&
      x8 == 1) {
    *outErr = -2;
    return true;
  }
  if (x1 == 1 && x2 == 0 && x3 == 0 && x4 == 1 && x5 == 1 && x6 == 1 && x7 == 1 &&
      x8 == 1) {
    *outErr = -8;
    return true;
  }
  if (x1 == 0 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 1 && x6 == 1 && x7 == 1 &&
      x8 == 1) {
    *outErr = -10;
    return true;
  }
  if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 0 && x6 == 1 && x7 == 1 &&
      x8 == 1) {
    *outErr = 1;
    return true;
  }
  if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 0 && x6 == 0 && x7 == 1 &&
      x8 == 1) {
    *outErr = 2;
    return true;
  }
  if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 1 && x6 == 0 && x7 == 0 &&
      x8 == 1) {
    *outErr = 8;
    return true;
  }
  if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 1 && x6 == 1 && x7 == 1 &&
      x8 == 0) {
    *outErr = 10;
    return true;
  }
  if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 0 && x6 == 1 && x7 == 1 &&
      x8 == 1) {
    *outErr = 0;
    return true;
  }

  return false;
}

uint8_t Sensor_IsOnLine(uint8_t sensorBit) {
  if (IR_LINE_IS_ZERO) {
    return (sensorBit == 0) ? 1 : 0;
  }
  return (sensorBit != 0) ? 1 : 0;
}

int16_t Compute_Fallback_Line_Error_X100(uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4,
                                         uint8_t x5, uint8_t x6, uint8_t x7, uint8_t x8) {
  const uint8_t bits[IR_NUM] = {x1, x2, x3, x4, x5, x6, x7, x8};
  const int16_t weights[IR_NUM] = {-700, -500, -300, -100, 100, 300, 500, 700};

  int32_t weightedSum = 0;
  uint8_t lineCount = 0;

  const uint8_t centerCoreCount = Sensor_IsOnLine(x4) + Sensor_IsOnLine(x5);
  const uint8_t centerWideCount =
      Sensor_IsOnLine(x3) + Sensor_IsOnLine(x4) + Sensor_IsOnLine(x5) + Sensor_IsOnLine(x6);

  for (uint8_t i = 0; i < IR_NUM; i++) {
    if (!Sensor_IsOnLine(bits[i])) {
      continue;
    }
    weightedSum += weights[i];
    lineCount++;
  }

  if (lineCount == 0) {
    return 0;
  }

  int16_t errX100 = static_cast<int16_t>(weightedSum / lineCount);
  errX100 = static_cast<int16_t>(errX100 + LINE_CENTER_BIAS_X100);

  if (centerCoreCount == 2 && abs(errX100) <= 120) {
    return 0;
  }
  if (centerCoreCount >= 1 && centerWideCount >= 3) {
    errX100 = static_cast<int16_t>((errX100 * 4) / 5);
  }

  return errX100;
}

int16_t Limit_Track_Turn_Slew(int16_t targetTurnCmd,
                              int16_t maxStep,
                              bool allowZeroCrossBrake) {
  if (maxStep <= 0) {
    return targetTurnCmd;
  }

  const bool lastWasTrackLike =
      (gLastTrackMode == TRACK_MODE_TRACK || gLastTrackMode == TRACK_MODE_ARC);
  if (!lastWasTrackLike) {
    return targetTurnCmd;
  }

  const bool signChanged =
      ((gLastAppliedTurnCmd < 0 && targetTurnCmd > 0) ||
       (gLastAppliedTurnCmd > 0 && targetTurnCmd < 0));
  if (allowZeroCrossBrake && signChanged) {
    return 0;
  }

  if (targetTurnCmd > gLastAppliedTurnCmd + maxStep) {
    return static_cast<int16_t>(gLastAppliedTurnCmd + maxStep);
  }
  if (targetTurnCmd < gLastAppliedTurnCmd - maxStep) {
    return static_cast<int16_t>(gLastAppliedTurnCmd - maxStep);
  }
  return targetTurnCmd;
}

int16_t Limit_Speed_Command_Slew(int16_t targetSpeedCmd,
                                 int16_t accelStep,
                                 int16_t decelStep) {
  if (targetSpeedCmd == 0) {
    return 0;
  }
  if (accelStep <= 0 && decelStep <= 0) {
    return targetSpeedCmd;
  }

  const int16_t lastSpeedCmd = gLastAppliedSpeedCmd;
  if (targetSpeedCmd > lastSpeedCmd) {
    if (accelStep <= 0) {
      return targetSpeedCmd;
    }
    const int16_t maxAllowed = static_cast<int16_t>(lastSpeedCmd + accelStep);
    return (targetSpeedCmd > maxAllowed) ? maxAllowed : targetSpeedCmd;
  }
  if (targetSpeedCmd < lastSpeedCmd) {
    if (decelStep <= 0) {
      return targetSpeedCmd;
    }
    const int16_t minAllowed = static_cast<int16_t>(lastSpeedCmd - decelStep);
    return (targetSpeedCmd < minAllowed) ? minAllowed : targetSpeedCmd;
  }
  return targetSpeedCmd;
}

int16_t Limit_Turn_For_Forward_Motion(int16_t speedCmd,
                                      int16_t turnCmd,
                                      int16_t minInnerWheelCmd) {
  if (speedCmd <= 0 || minInnerWheelCmd < 0) {
    return turnCmd;
  }

  const int16_t usableSpeed = static_cast<int16_t>(speedCmd - minInnerWheelCmd);
  if (usableSpeed <= 0) {
    return 0;
  }

  const float maxTurnF = (static_cast<float>(usableSpeed) * 1000.0f) / CAR_APB;
  const int16_t maxTurnCmd = static_cast<int16_t>(maxTurnF);
  if (maxTurnCmd <= 0) {
    return 0;
  }

  return static_cast<int16_t>(constrain(turnCmd, -maxTurnCmd, maxTurnCmd));
}

int16_t Resolve_Track_Min_Inner_Wheel_Cmd(uint8_t lineMode, int16_t absErrX100) {
  if (lineMode == TRACK_MODE_ARC) {
    return ARC_MIN_INNER_WHEEL_CMD;
  }
  if (lineMode != TRACK_MODE_TRACK) {
    return 0;
  }
  if (absErrX100 <= CENTER_FINE_ERR_X100) {
    return TRACK_MIN_INNER_WHEEL_CMD_FINE;
  }
  if (absErrX100 <= SPEED_DROP_HIGH_ERR_X100) {
    return TRACK_MIN_INNER_WHEEL_CMD_MEDIUM;
  }
  return TRACK_MIN_INNER_WHEEL_CMD_LARGE;
}
