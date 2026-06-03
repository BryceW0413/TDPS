#pragma once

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

  Serial.print("US AVG L=");
  Serial_Print_Ultrasonic_Value(leftCm);
  Serial.print(" U=");
  Serial_Print_Ultrasonic_Value(upCm);
  Serial.print(" R=");
  Serial_Print_Ultrasonic_Value(rightCm);
  Serial.println();
}

bool Is_Obstacle_Cm(float cm) {
  return Is_Valid_Cm(cm) &&
         cm >= static_cast<float>(OBSTACLE_DETECT_MIN_CM) &&
         cm <= static_cast<float>(OBSTACLE_DETECT_MAX_CM);
}

void Update_Obstacle_Display_Side() {
  const float leftCm = Read_Ultrasonic_Average_Cm(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
  const float rightCm = Read_Ultrasonic_Average_Cm(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);

  const bool leftHit = Is_Obstacle_Cm(leftCm);
  const bool rightHit = Is_Obstacle_Cm(rightCm);

  if (leftHit && !rightHit) {
    gObstacleDisplaySide = -1;
  } else if (rightHit && !leftHit) {
    gObstacleDisplaySide = 1;
  } else {
    gObstacleDisplaySide = 0;
  }
}
