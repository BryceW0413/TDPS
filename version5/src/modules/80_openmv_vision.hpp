#pragma once

void Vision_Handle_Event(const char *eventName, uint32_t nowMs) {
  if (eventName == nullptr) {
    return;
  }

  strncpy(gLastVisionEvent, eventName, sizeof(gLastVisionEvent) - 1);
  gLastVisionEvent[sizeof(gLastVisionEvent) - 1] = '\0';

  if (strcmp(eventName, "START") == 0) {
    if (!gRaceStarted) {
      gRaceStarted = true;
      gRaceStartMs = nowMs;
    }
    return;
  }

  if (strcmp(eventName, "FINISH") == 0) {
    if (!gRaceFinished && !gFinishPending) {
      gFinishPending = true;
      gFinishPendingStartMs = nowMs;
      gNode10DecisionPending = false;
      gNavOverrideUntilMs = 0;
      gLoraBurstActive = false;
      gLoraBurstRemaining = 0;
      if (ENABLE_DEBUG_PRINT) {
        Serial.print("Vision FINISH received, delaying stop ");
        Serial.print(VISION_FINISH_DELAY_MS);
        Serial.println(" ms.");
      }
    }
    return;
  }

  if (strcmp(eventName, "RESET") == 0) {
    Navigator_Reset();
  }
}

void Vision_Handle_Clock(const char *clockStr) {
  if (clockStr == nullptr || strlen(clockStr) != 8) {
    return;
  }
  strncpy(gCurrentClockHHMMSS, clockStr, sizeof(gCurrentClockHHMMSS) - 1);
  gCurrentClockHHMMSS[sizeof(gCurrentClockHHMMSS) - 1] = '\0';
}

void Debug_Print_Node_Reject(const char *reason, int idx, int conf, uint32_t nowMs,
                             int extraA = -1, int extraB = -1) {
  if (!ENABLE_DEBUG_PRINT) {
    return;
  }

  static uint32_t lastPrintMs = 0;
  if ((nowMs - lastPrintMs) < 80) {
    return;
  }
  lastPrintMs = nowMs;

  Serial.print("Node reject idx=");
  Serial.print(idx);
  Serial.print(" conf=");
  Serial.print(conf);
  Serial.print(" reason=");
  Serial.print(reason);
  if (extraA >= 0) {
    Serial.print(" a=");
    Serial.print(extraA);
  }
  if (extraB >= 0) {
    Serial.print(" b=");
    Serial.print(extraB);
  }
  Serial.print(" lineCnt=");
  Serial.print(gCurrentLineCount);
  Serial.print(" side=");
  Serial.print(gCurrentLeftSideCount);
  Serial.print("/");
  Serial.println(gCurrentRightSideCount);
}

void Vision_Handle_Node(int idx, int conf, uint32_t nowMs) {
  if (idx < 1 || idx > NAV_NODE_COUNT || conf < OPENMV_MIN_NODE_CONF) {
    Debug_Print_Node_Reject("range_or_conf", idx, conf, nowMs,
                            NAV_NODE_COUNT, OPENMV_MIN_NODE_CONF);
    return;
  }

  if (gRaceFinished || gFinishPending) {
    Debug_Print_Node_Reject("finish_hold", idx, conf, nowMs,
                            static_cast<int>(gRaceFinished ? 1 : 0),
                            static_cast<int>(gFinishPending ? 1 : 0));
    return;
  }

  if (!gRaceStarted) {
    gRaceStarted = true;
    gRaceStartMs = nowMs;
  }

  if (gNode10DecisionPending || nowMs < gNavOverrideUntilMs) {
    Debug_Print_Node_Reject("nav_busy", idx, conf, nowMs,
                            static_cast<int>(gNode10DecisionPending ? 1 : 0),
                            static_cast<int>(gNavOverrideUntilMs > nowMs ?
                                             (gNavOverrideUntilMs - nowMs) : 0));
    return;
  }

  if (!OPENMV_NODE_DIRECT_ACTION_MODE) {
    if (gCurrentLineCount < NODE_ACCEPT_MIN_LINE_COUNT) {
      Debug_Print_Node_Reject("line_count_low", idx, conf, nowMs,
                              gCurrentLineCount, NODE_ACCEPT_MIN_LINE_COUNT);
      return;
    }
    if (gCurrentLeftSideCount < NODE_ACCEPT_MIN_SIDE_COUNT ||
        gCurrentRightSideCount < NODE_ACCEPT_MIN_SIDE_COUNT) {
      Debug_Print_Node_Reject("side_count_low", idx, conf, nowMs,
                              gCurrentLeftSideCount, gCurrentRightSideCount);
      return;
    }
  }
  if ((nowMs - gLastNodeAcceptedMs) < NODE_ACCEPT_MIN_INTERVAL_MS) {
    Debug_Print_Node_Reject("cooldown", idx, conf, nowMs,
                            static_cast<int>(nowMs - gLastNodeAcceptedMs),
                            NODE_ACCEPT_MIN_INTERVAL_MS);
    return;
  }

  const uint8_t nodeIdx = static_cast<uint8_t>(idx);
  const uint8_t expected = static_cast<uint8_t>(gNavLastHandledNode + 1);
  if (!OPENMV_NODE_DIRECT_ACTION_MODE && nodeIdx != expected) {
    Debug_Print_Node_Reject("seq_mismatch", idx, conf, nowMs, expected, gNavLastHandledNode);
    return;
  }

  gLastVisionNodeIdx = nodeIdx;
  gLastVisionConf = conf;
  strncpy(gLastVisionEvent, "NODE", sizeof(gLastVisionEvent) - 1);
  gLastVisionEvent[sizeof(gLastVisionEvent) - 1] = '\0';
  gLastNodeAcceptedMs = nowMs;
  gNavLastHandledNode = nodeIdx;

  if (ENABLE_DEBUG_PRINT) {
    Serial.print("Node accepted idx=");
    Serial.print(nodeIdx);
    Serial.print(" conf=");
    Serial.print(conf);
    Serial.print(" action=");
    Serial.println(NavAction_To_Text(ROUTE_ACTIONS[nodeIdx - 1]));
  }

  Navigator_Handle_Node_Action(nodeIdx, nowMs);
}

void Vision_Poll(uint32_t nowMs) {
  if (!gVisionEnabled) {
    return;
  }

  static bool inFrame = false;
  static char frameBuf[64] = {0};
  static uint8_t frameLen = 0;

  while (VisionSerial.available() > 0) {
    const uint8_t ch = static_cast<uint8_t>(VisionSerial.read());

    if (ch == '$') {
      inFrame = true;
      frameLen = 0;
      frameBuf[frameLen++] = static_cast<char>(ch);
      continue;
    }
    if (!inFrame) {
      continue;
    }
    if (frameLen < sizeof(frameBuf) - 1) {
      frameBuf[frameLen++] = static_cast<char>(ch);
    } else {
      inFrame = false;
      frameLen = 0;
      continue;
    }

    if (ch == '#') {
      frameBuf[frameLen] = '\0';
      inFrame = false;
      frameLen = 0;

      if (ENABLE_OPENMV_SERIAL_ECHO) {
        Serial.println(frameBuf);
      }

      if (strncmp(frameBuf, "$E,", 3) == 0) {
        char eventName[20] = {0};
        if (sscanf(frameBuf, "$E,%19[^#]#", eventName) == 1) {
          Vision_Handle_Event(eventName, nowMs);
        }
        continue;
      }
      if (strncmp(frameBuf, "$C,", 3) == 0) {
        char clockText[9] = {0};
        if (sscanf(frameBuf, "$C,%8[^#]#", clockText) == 1) {
          Vision_Handle_Clock(clockText);
        }
        continue;
      }
      if (strncmp(frameBuf, "$N,", 3) == 0) {
        int idx = 0;
        int conf = 0;
        if (sscanf(frameBuf, "$N,%d,%d#", &idx, &conf) == 2) {
          Vision_Handle_Node(idx, conf, nowMs);
        }
      }
    }
  }
}

