#pragma once

// LoRa reporting, OpenMV frame parsing, and navigator override application.

void Format_MMSS(uint32_t elapsedMs, char *out, size_t outSize) {
  if (out == nullptr || outSize < 6) {
    return;
  }
  const uint32_t totalSec = elapsedMs / 1000UL;
  const uint32_t mm = totalSec / 60UL;
  const uint32_t ss = totalSec % 60UL;
  snprintf(out, outSize, "%02lu:%02lu", static_cast<unsigned long>(mm),
           static_cast<unsigned long>(ss));
}

void Build_LoRa_Payload(uint32_t nowMs, char *outPayload, size_t outSize) {
  if (outPayload == nullptr || outSize < 8) {
    return;
  }

  char elapsedMMSS[8] = {0};
  const uint32_t elapsedMs = nowMs - gControlStartMs;
  Format_MMSS(elapsedMs, elapsedMMSS, sizeof(elapsedMMSS));

  const char *clockSource = gRtcDetected ? gRtcClockHHMMSS : gCurrentClockHHMMSS;
  snprintf(outPayload, outSize, "%s %s %s %s", clockSource, TEAM_NUMBER, TEAM_NAME,
           elapsedMMSS);
}

void LoRa_Send_Fixed_Frame(const char *payload) {
  if (payload == nullptr) {
    return;
  }

  const uint8_t header[3] = {LORA_FIXED_TARGET_HIGH, LORA_FIXED_TARGET_LOW, LORA_FIXED_CHANNEL};
  LoraSerial.write(header, sizeof(header));
  LoraSerial.write(reinterpret_cast<const uint8_t *>(payload), strlen(payload));
}

void LoRa_Start_Burst(uint32_t nowMs) {
  Build_LoRa_Payload(nowMs, gLoraBurstPayload, sizeof(gLoraBurstPayload));
  LoRa_Send_Fixed_Frame(gLoraBurstPayload);
  gLoraBurstRemaining = (LORA_BURST_SENDS > 0) ? static_cast<uint8_t>(LORA_BURST_SENDS - 1) : 0;
  gLoraBurstNextSendMs = nowMs + LORA_BURST_GAP_MS;
  gLoraBurstActive = (gLoraBurstRemaining > 0);
  if (ENABLE_DEBUG_PRINT) {
    Serial.print("LoRa fixed TX CH=");
    Serial.print(LORA_FIXED_CHANNEL);
    Serial.print(" target=0x");
    Serial.print(LORA_FIXED_TARGET_HIGH, HEX);
    Serial.print(LORA_FIXED_TARGET_LOW, HEX);
    Serial.print(" payload=");
    Serial.println(gLoraBurstPayload);
  }
}

void Poll_LoRa_Burst(uint32_t nowMs) {
  if (!gLoraBurstActive) {
    return;
  }
  if (nowMs < gLoraBurstNextSendMs) {
    return;
  }

  LoRa_Send_Fixed_Frame(gLoraBurstPayload);
  if (gLoraBurstRemaining > 0) {
    gLoraBurstRemaining--;
  }
  if (gLoraBurstRemaining == 0) {
    gLoraBurstActive = false;
    return;
  }
  gLoraBurstNextSendMs = nowMs + LORA_BURST_GAP_MS;
}

void Poll_Arch_LoRa(uint32_t nowMs) {
  static uint32_t lastSampleMs = 0;
  if (!ENABLE_ARCH_LORA) {
    return;
  }
  if (gLoraSentCount >= LORA_MAX_SEND_COUNT || gRaceFinished || !gRaceStarted) {
    return;
  }
  if (nowMs < gArchCooldownUntilMs) {
    return;
  }
  if ((nowMs - lastSampleMs) < ARCH_SAMPLE_PERIOD_MS) {
    return;
  }
  lastSampleMs = nowMs;

  const float upCm = Read_Ultrasonic_Average_Cm(US_UP_TRIG_PIN, US_UP_ECHO_PIN);
  const bool inTriggerWindow =
      Is_Valid_Cm(upCm) &&
      upCm >= static_cast<float>(ARCH_TRIGGER_MIN_CM) &&
      upCm <= static_cast<float>(ARCH_TRIGGER_MAX_CM);
  const bool released = !Is_Valid_Cm(upCm) || upCm > static_cast<float>(ARCH_RELEASE_CM);

  if (gArchArmed) {
    if (inTriggerWindow) {
      gArchLowHits++;
      if (gArchLowHits >= ARCH_STABLE_HITS) {
        LoRa_Start_Burst(nowMs);
        gLoraSentCount++;
        gArchArmed = false;
        gArchLowHits = 0;
        gArchHighHits = 0;
        gArchCooldownUntilMs = nowMs + ARCH_RECHECK_COOLDOWN_MS;
      }
    } else {
      gArchLowHits = 0;
    }
    return;
  }

  if (released) {
    gArchHighHits++;
    if (gArchHighHits >= ARCH_STABLE_HITS) {
      gArchArmed = true;
      gArchHighHits = 0;
    }
  } else {
    gArchHighHits = 0;
  }
}

void Vision_Handle_Event(const char *eventName, uint32_t nowMs) {
  if (eventName == nullptr) {
    return;
  }

  strncpy(gLastVisionEvent, eventName, sizeof(gLastVisionEvent) - 1);
  gLastVisionEvent[sizeof(gLastVisionEvent) - 1] = '\0';
  gLastVisionConf = 99;

  if (strcmp(eventName, "START") == 0) {
    if (!gRaceStarted) {
      gRaceStarted = true;
      gRaceStartMs = nowMs;
    }
    gDisplayMode = DISPLAY_LINE_HUD;
    return;
  }

  if (strcmp(eventName, "FINISH") == 0) {
    gRaceFinished = true;
    gNavArcModeActive = false;
    gNavOverrideUntilMs = 0;
    gObstacleDecisionPending = false;
    gLoraBurstActive = false;
    gLoraBurstRemaining = 0;
    gDisplayMode = DISPLAY_LINE_HUD;
    strncpy(gLineHudState, "STOP", sizeof(gLineHudState) - 1);
    gLineHudState[sizeof(gLineHudState) - 1] = '\0';
    return;
  }

  if (strcmp(eventName, "RESET") == 0) {
    Navigator_Reset();
    return;
  }
}

void Vision_Handle_Clock(const char *clockStr) {
  if (clockStr == nullptr) {
    return;
  }
  if (strlen(clockStr) != 8) {
    return;
  }
  strncpy(gCurrentClockHHMMSS, clockStr, sizeof(gCurrentClockHHMMSS) - 1);
  gCurrentClockHHMMSS[sizeof(gCurrentClockHHMMSS) - 1] = '\0';
}

void Vision_Handle_Node(int idx, int conf, uint32_t nowMs) {
  if (idx < NAV_NODE_START_INDEX || idx > NAV_NODE_COUNT || conf < OPENMV_MIN_NODE_CONF) {
    return;
  }

  if (!gRaceStarted) {
    gRaceStarted = true;
    gRaceStartMs = nowMs;
  }

  if (NODE_ACCEPT_REQUIRE_INTERSECTION && gCurrentLineCount < NODE_ACCEPT_MIN_LINE_COUNT) {
    return;
  }
  if (NODE_ACCEPT_REQUIRE_BOTH_SIDES &&
      (gCurrentLeftSideCount < NODE_ACCEPT_MIN_SIDE_COUNT ||
       gCurrentRightSideCount < NODE_ACCEPT_MIN_SIDE_COUNT)) {
    return;
  }
  if ((nowMs - gLastNodeAcceptedMs) < NODE_ACCEPT_MIN_INTERVAL_MS) {
    return;
  }

  const uint8_t nodeIdx = static_cast<uint8_t>(idx);
  const uint8_t expected = static_cast<uint8_t>(gNavLastHandledNode + 1);
  if (nodeIdx != expected) {
    return;
  }

  gLastVisionNodeIdx = nodeIdx;
  gLastVisionConf = conf;
  strncpy(gLastVisionEvent, "NODE", sizeof(gLastVisionEvent) - 1);
  gLastVisionEvent[sizeof(gLastVisionEvent) - 1] = '\0';

  gLastNodeAcceptedMs = nowMs;
  gNavLastHandledNode = nodeIdx;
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
        continue;
      }
    }
  }
}

void Apply_Navigator_Override(uint32_t nowMs,
                              int16_t *speedCmd,
                              int16_t *turnCmd,
                              uint8_t *lineMode) {
  if (speedCmd == nullptr || turnCmd == nullptr || lineMode == nullptr) {
    return;
  }

  if (gRaceFinished || gOfftrackLatched) {
    *speedCmd = 0;
    *turnCmd = 0;
    *lineMode = gRaceFinished ? TRACK_MODE_FINISH : TRACK_MODE_OFFTRACK;
    PID_IR_Reset();
    return;
  }

  if (gObstacleDecisionPending) {
    *speedCmd = 0;
    *turnCmd = 0;
    *lineMode = TRACK_MODE_OBS_WAIT;
    PID_IR_Reset();
    return;
  }

  if (nowMs < gNavOverrideUntilMs) {
    *speedCmd = gNavOverrideSpeed;
    *turnCmd = gNavOverrideTurn;
    *lineMode = gNavOverrideMode;
    PID_IR_Reset();
    return;
  }

  if (gNavArcModeActive) {
    if (*speedCmd > NAV_ARC_SPEED) {
      *speedCmd = NAV_ARC_SPEED;
    }
    const int mergedTurn = static_cast<int>(*turnCmd) +
                           static_cast<int>(Get_Arc_Dir() * NAV_ARC_BIAS_TURN_CMD);
    *turnCmd = static_cast<int16_t>(constrain(mergedTurn, -MAX_TURN_CMD, MAX_TURN_CMD));
    *lineMode = TRACK_MODE_ARC;
  }
}
