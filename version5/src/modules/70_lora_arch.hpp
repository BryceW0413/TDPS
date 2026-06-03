#pragma once

void Format_MMSS(uint32_t elapsedMs, char *out, size_t outSize) {
  if (out == nullptr || outSize < 6) {
    return;
  }
  const uint32_t totalSec = elapsedMs / 1000UL;
  const uint32_t mm = totalSec / 60UL;
  const uint32_t ss = totalSec % 60UL;
  snprintf(out, outSize, "%02lu:%02lu",
           static_cast<unsigned long>(mm),
           static_cast<unsigned long>(ss));
}

void Build_LoRa_Payload(uint32_t nowMs, char *outPayload, size_t outSize) {
  if (outPayload == nullptr || outSize < 8) {
    return;
  }

  char elapsedMMSS[8] = {0};
  Format_MMSS(nowMs - gControlStartMs, elapsedMMSS, sizeof(elapsedMMSS));

  const char *clockSource = gRtcDetected ? gRtcClockHHMMSS : gCurrentClockHHMMSS;
  snprintf(outPayload, outSize, "%s %s %s %s",
           clockSource, TEAM_NUMBER, TEAM_NAME, elapsedMMSS);
}

void LoRa_Send_Fixed_Frame(const char *payload) {
  if (payload == nullptr) {
    return;
  }

  const uint8_t header[3] = {
      LORA_FIXED_TARGET_HIGH, LORA_FIXED_TARGET_LOW, LORA_FIXED_CHANNEL};
  LoraSerial.write(header, sizeof(header));
  LoraSerial.write(reinterpret_cast<const uint8_t *>(payload), strlen(payload));
  if (APPEND_PAYLOAD_LF) {
    LoraSerial.write(static_cast<uint8_t>('\n'));
  }
  LoraSerial.flush();
}

void LoRa_Start_Burst(uint32_t nowMs) {
  Build_LoRa_Payload(nowMs, gLoraBurstPayload, sizeof(gLoraBurstPayload));
  LoRa_Send_Fixed_Frame(gLoraBurstPayload);
  gLoraBurstRemaining =
      (LORA_BURST_SENDS > 0) ? static_cast<uint8_t>(LORA_BURST_SENDS - 1) : 0;
  gLoraBurstNextSendMs = nowMs + LORA_BURST_GAP_MS;
  gLoraBurstActive = (gLoraBurstRemaining > 0);
  if (ENABLE_DEBUG_PRINT) {
    Serial.print("LoRa TX fixed: ");
    Serial.println(gLoraBurstPayload);
  }
}

void Poll_LoRa_Burst(uint32_t nowMs) {
  if (!gLoraBurstActive || nowMs < gLoraBurstNextSendMs) {
    return;
  }

  LoRa_Send_Fixed_Frame(gLoraBurstPayload);
  gLoraBurstRemaining--;
  if (gLoraBurstRemaining == 0) {
    gLoraBurstActive = false;
    return;
  }
  gLoraBurstNextSendMs = nowMs + LORA_BURST_GAP_MS;
}

void Poll_Arch_LoRa(uint32_t nowMs) {
  if (!ENABLE_ARCH_LORA || gLoraSentCount >= LORA_MAX_SEND_COUNT ||
      gRaceFinished || !gRaceStarted) {
    return;
  }
  if (nowMs < gArchCooldownUntilMs) {
    return;
  }

  static uint32_t lastSampleMs = 0;
  if ((nowMs - lastSampleMs) < ARCH_SAMPLE_PERIOD_MS) {
    return;
  }
  lastSampleMs = nowMs;

  const float upCm = Read_Ultrasonic_Average_Cm(US_UP_TRIG_PIN, US_UP_ECHO_PIN);
  const bool triggered =
      Is_Valid_Cm(upCm) &&
      upCm >= static_cast<float>(ARCH_TRIGGER_MIN_CM) &&
      upCm <= static_cast<float>(ARCH_TRIGGER_MAX_CM);
  const bool released = !Is_Valid_Cm(upCm) ||
                        upCm > static_cast<float>(ARCH_RELEASE_CM);

  if (gArchArmed) {
    if (triggered) {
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
