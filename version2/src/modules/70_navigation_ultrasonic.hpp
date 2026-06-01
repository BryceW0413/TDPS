#pragma once

// Route actions, ultrasonic sensing, and obstacle decisions.

const NavAction *Get_Active_Route_Actions() {
  return ROUTE_MIRROR ? ROUTE_B_ACTIONS : ROUTE_A_ACTIONS;
}

int8_t Get_Arc_Dir() {
  return ROUTE_MIRROR ? NAV_ARC_DIR_ROUTE_B : NAV_ARC_DIR_ROUTE_A;
}

float Read_Ultrasonic_Cm_Once(uint32_t trigPin, uint32_t echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  const unsigned long pulseUs = pulseIn(echoPin, HIGH, US_PULSE_TIMEOUT_US);
  if (pulseUs == 0) {
    return -1.0f;
  }
  return static_cast<float>(pulseUs) * 0.0343f * 0.5f;
}

bool Is_Valid_Cm(float cm) {
  return cm >= static_cast<float>(US_VALID_MIN_CM) &&
         cm <= static_cast<float>(US_VALID_MAX_CM);
}

float Read_Ultrasonic_Average_Cm(uint32_t trigPin, uint32_t echoPin) {
  float sum = 0.0f;
  uint8_t validCount = 0;

  for (uint8_t i = 0; i < US_AVG_SAMPLES; i++) {
    const float cm = Read_Ultrasonic_Cm_Once(trigPin, echoPin);
    if (Is_Valid_Cm(cm)) {
      sum += cm;
      validCount++;
    }
    if (i + 1 < US_AVG_SAMPLES) {
      delay(US_SAMPLE_GAP_MS);
    }
  }

  if (validCount == 0) {
    return -1.0f;
  }
  return sum / static_cast<float>(validCount);
}

void Serial_Print_Ultrasonic_Value(float cm) {
  if (Is_Valid_Cm(cm)) {
    Serial.print(cm, 2);
  } else {
    Serial.print("-1.00");
  }
}

void Debug_Report_Ultrasonic(uint32_t nowMs) {
  if (!ENABLE_ULTRASONIC_SERIAL_DEBUG) {
    return;
  }

  static uint32_t lastPrintMs = 0;
  if ((nowMs - lastPrintMs) < ULTRASONIC_DEBUG_PERIOD_MS) {
    return;
  }
  lastPrintMs = nowMs;

  const float leftCm = Read_Ultrasonic_Average_Cm(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
  const float upCm = Read_Ultrasonic_Average_Cm(US_UP_TRIG_PIN, US_UP_ECHO_PIN);
  const float rightCm = Read_Ultrasonic_Average_Cm(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);

  Serial.print("US AVG  L=");
  Serial_Print_Ultrasonic_Value(leftCm);
  Serial.print(" cm  U=");
  Serial_Print_Ultrasonic_Value(upCm);
  Serial.print(" cm  R=");
  Serial_Print_Ultrasonic_Value(rightCm);
  Serial.println(" cm");
}

void Nav_Set_Override(uint32_t nowMs,
                      uint16_t holdMs,
                      int16_t speed,
                      int16_t turn,
                      uint8_t modeTag) {
  gNavOverrideUntilMs = nowMs + holdMs;
  gNavOverrideSpeed = speed;
  gNavOverrideTurn = turn;
  gNavOverrideMode = modeTag;
}

void Navigator_Reset() {
  gRaceStarted = false;
  gRaceStartMs = 0;
  gRaceFinished = false;

  gNavLastHandledNode = NAV_NODE_START_INDEX - 1;
  gLastNodeAcceptedMs = 0;
  gNavOverrideUntilMs = 0;
  gNavOverrideSpeed = 0;
  gNavOverrideTurn = 0;
  gNavOverrideMode = 0;
  gNavArcModeActive = false;
  gObstacleDecisionDir = 0;
  gObstacleDecisionPending = false;
  gObstacleRecheckAtMs = 0;
  gObstaclePendingStartMs = 0;
  gObstacleDisplaySide = 0;

  gOfftrackLatched = false;
  gNoLineStartMs = 0;
  gNoLineTiming = false;

  gDisplayMode = DISPLAY_LINE_HUD;
  gRadarViewStartMs = 0;
  strncpy(gLineHudState, "STOP", sizeof(gLineHudState) - 1);
  gLineHudState[sizeof(gLineHudState) - 1] = '\0';
  gLastAppliedSpeedCmd = 0;
  gLastAppliedTurnCmd = 0;
  gLastTrackMode = TRACK_MODE_WAIT_IR;
  gLostHoldUntilMs = 0;
  gLostHoldSpeedCmd = 0;
  gLostHoldTurnCmd = 0;

  gLoraBurstActive = false;
  gLoraBurstRemaining = 0;
  gLoraBurstNextSendMs = 0;
  gLoraBurstPayload[0] = '\0';
  gLoraSentCount = 0;
  gArchArmed = true;
  gArchLowHits = 0;
  gArchHighHits = 0;
  gArchCooldownUntilMs = 0;
  gLineMode = START_MODE;
  gLastVz = (START_MODE == MODE_RIGHT) ? VZ_SEARCH_RIGHT : VZ_SEARCH_LEFT;
  gTurnUntilFrame = 0;
  gIrFrameCount = 0;
}

ObstacleSense Classify_Obstacle_Side(float cm) {
  if (!Is_Valid_Cm(cm)) {
    return OBSTACLE_INVALID;
  }
  if (cm >= static_cast<float>(OBSTACLE_DETECT_MIN_CM) &&
      cm <= static_cast<float>(OBSTACLE_DETECT_MAX_CM)) {
    return OBSTACLE_HIT;
  }
  return OBSTACLE_CLEAR;
}

int8_t Decide_Obstacle_Dir() {
  const float leftCm = Read_Ultrasonic_Average_Cm(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
  const float rightCm = Read_Ultrasonic_Average_Cm(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
  const ObstacleSense leftState = Classify_Obstacle_Side(leftCm);
  const ObstacleSense rightState = Classify_Obstacle_Side(rightCm);

  if (leftState == OBSTACLE_HIT && rightState == OBSTACLE_CLEAR) {
    gObstacleDisplaySide = -1;
    return 1;  // obstacle on left => turn right
  }
  if (rightState == OBSTACLE_HIT && leftState == OBSTACLE_CLEAR) {
    gObstacleDisplaySide = 1;
    return -1;  // obstacle on right => turn left
  }

  if (leftState == OBSTACLE_CLEAR && rightState == OBSTACLE_CLEAR) {
    gObstacleDisplaySide = 0;
    return -1;  // default left when both sides are clear
  }

  gObstacleDisplaySide = 0;
  return 0;
}

void Nav_Apply_Dir_Turn(uint32_t nowMs, int8_t dir) {
  Nav_Set_Override(nowMs, NAV_TURN_HOLD_MS, NAV_TURN_SPEED,
                   static_cast<int16_t>(dir * NAV_TURN_CMD), TRACK_MODE_NAV);
}

void Navigator_Handle_Node_Action(uint8_t nodeIdx, uint32_t nowMs) {
  if (nodeIdx == 0 || nodeIdx > NAV_NODE_COUNT) {
    return;
  }

  const NavAction action = Get_Active_Route_Actions()[nodeIdx - 1];
  if (action == NAV_STRAIGHT) {
    Nav_Set_Override(nowMs, NAV_STRAIGHT_HOLD_MS, NAV_STRAIGHT_SPEED, 0, TRACK_MODE_NAV);
    return;
  }

  if (action == NAV_LEFT) {
    Nav_Apply_Dir_Turn(nowMs, -1);
    return;
  }

  if (action == NAV_RIGHT) {
    Nav_Apply_Dir_Turn(nowMs, 1);
    return;
  }

  if (action == NAV_OBS) {
    if (!ENABLE_OBSTACLE_NAV) {
      Nav_Set_Override(nowMs, NAV_STRAIGHT_HOLD_MS, NAV_STRAIGHT_SPEED, 0, TRACK_MODE_NAV);
      return;
    }
    gObstacleDecisionDir = 0;
    gObstacleDisplaySide = 0;
    gObstacleDecisionPending = true;
    gObstaclePendingStartMs = nowMs;
    gObstacleRecheckAtMs = nowMs + OBSTACLE_SETTLE_MS;
    gNavOverrideUntilMs = 0;
    gNavOverrideSpeed = 0;
    gNavOverrideTurn = 0;
    gNavOverrideMode = TRACK_MODE_OBS_WAIT;
    gDisplayMode = DISPLAY_RADAR_VIEW;
    gRadarViewStartMs = nowMs;
    return;
  }

  if (action == NAV_FOLLOW_OBS) {
    if (!ENABLE_OBSTACLE_NAV) {
      Nav_Set_Override(nowMs, NAV_STRAIGHT_HOLD_MS, NAV_STRAIGHT_SPEED, 0, TRACK_MODE_NAV);
      return;
    }
    if (gObstacleDecisionDir == 0) {
      gObstacleDecisionPending = true;
      gObstaclePendingStartMs = nowMs;
      gObstacleRecheckAtMs = nowMs + OBSTACLE_RECHECK_MS;
      return;
    }
    gObstacleDecisionPending = false;
    gObstaclePendingStartMs = 0;
    Nav_Apply_Dir_Turn(nowMs, gObstacleDecisionDir);
    return;
  }

  if (action == NAV_ARC) {
    gNavArcModeActive = true;
    Nav_Set_Override(nowMs, NAV_STRAIGHT_HOLD_MS, NAV_STRAIGHT_SPEED, 0, TRACK_MODE_ARC);
    return;
  }
}

void Navigator_Poll_Obstacle_Decision(uint32_t nowMs) {
  if (!ENABLE_OBSTACLE_NAV) {
    gObstacleDecisionPending = false;
    gObstaclePendingStartMs = 0;
    gObstacleDecisionDir = 0;
    return;
  }
  if (!gObstacleDecisionPending) {
    return;
  }
  if (gObstaclePendingStartMs != 0 &&
      (nowMs - gObstaclePendingStartMs) >= OBSTACLE_PENDING_CANCEL_MS) {
    gObstacleDecisionPending = false;
    gObstaclePendingStartMs = 0;
    gObstacleDecisionDir = 0;
    gDisplayMode = DISPLAY_LINE_HUD;
    if (ENABLE_DEBUG_PRINT || ENABLE_LINE_TRACK_SERIAL_DEBUG) {
      Serial.println("Obstacle decision timeout, continue line follow.");
    }
    return;
  }
  if (nowMs < gObstacleRecheckAtMs) {
    return;
  }

  const int8_t dir = Decide_Obstacle_Dir();
  if (dir == 0) {
    gObstacleRecheckAtMs = nowMs + OBSTACLE_RECHECK_MS;
    return;
  }

  gObstacleDecisionDir = dir;
  gObstacleDecisionPending = false;
  gObstaclePendingStartMs = 0;
  Nav_Apply_Dir_Turn(nowMs, dir);
}
