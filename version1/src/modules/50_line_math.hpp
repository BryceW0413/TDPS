#pragma once

// Line-following PID and sensor pattern table.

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
    *outErr = 0;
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

  if (centerCoreCount == 2 && abs(errX100) <= 180) {
    return 0;
  }
  if (centerCoreCount >= 1 && centerWideCount >= 2) {
    errX100 = static_cast<int16_t>((errX100 * 2) / 3);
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
