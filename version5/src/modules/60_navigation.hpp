#pragma once

void Nav_Set_Override(uint32_t nowMs, uint16_t holdMs, int16_t speedCmd,
                      int16_t turnCmd, uint8_t mode) {
  gNavOverrideUntilMs = nowMs + holdMs;
  gNavOverrideSpeed = speedCmd;
  gNavOverrideTurn = turnCmd;
  gNavOverrideMode = mode;
}

void Nav_Apply_Dir_Turn(uint32_t nowMs, int8_t dir) {
  Nav_Set_Override(nowMs, NAV_TURN_HOLD_MS, NAV_TURN_SPEED,
                   static_cast<int16_t>(dir * NAV_TURN_CMD), TRACK_MODE_NAV);
}

void Navigator_Reset() {
  gRaceStarted = false;
  gRaceFinished = false;
  gFinishPending = false;
  gFinishPendingStartMs = 0;
  gNavLastHandledNode = 0;
  gLastNodeAcceptedMs = 0;
  gNavOverrideUntilMs = 0;
  gNavOverrideSpeed = 0;
  gNavOverrideTurn = 0;
  gNavOverrideMode = TRACK_MODE_TRACK;
  gNode10BranchDir = 0;
  gNode10DecisionPending = false;
  gNode10DecisionAtMs = 0;
  gObstacleDisplaySide = 0;
  gLoraBurstActive = false;
  gLoraBurstRemaining = 0;
  gLoraBurstNextSendMs = 0;
  gLoraSentCount = 0;
  gArchArmed = true;
  gArchLowHits = 0;
  gArchHighHits = 0;
  gArchCooldownUntilMs = 0;
  gLoraBurstPayload[0] = '\0';
}

void Vision_Apply_Finish_Stop() {
  gRaceFinished = true;
  gFinishPending = false;
  gFinishPendingStartMs = 0;
  gNode10DecisionPending = false;
  gNavOverrideUntilMs = 0;
  gLoraBurstActive = false;
  gLoraBurstRemaining = 0;
}

void Vision_Poll_Finish_Delay(uint32_t nowMs) {
  if (!gFinishPending || gRaceFinished) {
    return;
  }

  if ((nowMs - gFinishPendingStartMs) < VISION_FINISH_DELAY_MS) {
    return;
  }

  Vision_Apply_Finish_Stop();
}

int8_t Sample_Node10_Button_Dir() {
  uint8_t leftVotes = 0;
  for (uint8_t i = 0; i < NODE10_BUTTON_SAMPLES; i++) {
    if (digitalRead(NODE10_BUTTON_PIN) == HIGH) {
      leftVotes++;
    }
    if (i + 1 < NODE10_BUTTON_SAMPLES) {
      delay(NODE10_BUTTON_SAMPLE_MS);
    }
  }
  return (leftVotes >= ((NODE10_BUTTON_SAMPLES / 2) + 1)) ? -1 : 1;
}

void Navigator_Handle_Node_Action(uint8_t nodeIdx, uint32_t nowMs) {
  if (nodeIdx == 0 || nodeIdx > NAV_NODE_COUNT) {
    return;
  }

  const NavAction action = ROUTE_ACTIONS[nodeIdx - 1];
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
  if (action == NAV_NODE10_WAIT) {
    gNode10DecisionPending = true;
    gNode10DecisionAtMs = nowMs + NODE10_STOP_MS;
    gObstacleDisplaySide = 0;
    Update_Obstacle_Display_Side();
    gNavOverrideUntilMs = 0;
    gNavOverrideSpeed = 0;
    gNavOverrideTurn = 0;
    gNavOverrideMode = TRACK_MODE_NODE10_WAIT;
    return;
  }
  if (action == NAV_FOLLOW_NODE10_DIR) {
    if (gNode10BranchDir == 0) {
      gNode10BranchDir = 1;
    }
    Nav_Apply_Dir_Turn(nowMs, gNode10BranchDir);
    return;
  }
  if (action == NAV_ARC_TO_RED) {
    Nav_Set_Override(nowMs, NAV_STRAIGHT_HOLD_MS, NAV_STRAIGHT_SPEED, 0, TRACK_MODE_NAV);
  }
}

void Navigator_Poll_Node10_Decision(uint32_t nowMs) {
  if (!gNode10DecisionPending || nowMs < gNode10DecisionAtMs) {
    return;
  }

  gNode10BranchDir = Sample_Node10_Button_Dir();
  Update_Obstacle_Display_Side();
  gNode10DecisionPending = false;
  gNode10DecisionAtMs = 0;
  Nav_Apply_Dir_Turn(nowMs, gNode10BranchDir);
}

void Apply_Navigator_Override(uint32_t nowMs, int16_t *speedCmd,
                              int16_t *turnCmd, uint8_t *trackMode) {
  if (speedCmd == nullptr || turnCmd == nullptr || trackMode == nullptr) {
    return;
  }

  if (gRaceFinished) {
    *speedCmd = 0;
    *turnCmd = 0;
    *trackMode = TRACK_MODE_FINISH;
    PID_IR_Reset();
    return;
  }

  if (gNode10DecisionPending) {
    *speedCmd = 0;
    *turnCmd = 0;
    *trackMode = TRACK_MODE_NODE10_WAIT;
    PID_IR_Reset();
    return;
  }

  if (nowMs < gNavOverrideUntilMs) {
    *speedCmd = gNavOverrideSpeed;
    *turnCmd = gNavOverrideTurn;
    *trackMode = gNavOverrideMode;
    PID_IR_Reset();
  }
}

void Run_Navigator_Only_No_IR(uint32_t nowMs) {
  Navigator_Poll_Node10_Decision(nowMs);

  int16_t speedCmd = 0;
  int16_t turnCmd = 0;
  uint8_t trackMode = TRACK_MODE_WAIT_IR;
  Apply_Navigator_Override(nowMs, &speedCmd, &turnCmd, &trackMode);

  Motion_Car_Control(speedCmd, 0, TURN_SIGN * turnCmd);
  gLastTrackMode = trackMode;
}
