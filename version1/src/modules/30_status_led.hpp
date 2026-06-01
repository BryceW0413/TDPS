#pragma once

// Communication status LED update.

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
  if (nowMs - lastToggleMs >= COMM_LED_BLINK_MS) {
    lastToggleMs = nowMs;
    ledLevel = !ledLevel;
    digitalWrite(LED_BUILTIN, ledLevel ? HIGH : LOW);
  }
#endif
}
