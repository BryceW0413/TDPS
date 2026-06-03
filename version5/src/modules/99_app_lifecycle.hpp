#pragma once

void setup() {
#ifdef LED_BUILTIN
  if (ENABLE_COMM_STATUS_LED) {
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, LOW);
  }
#endif

  if (ENABLE_DEBUG_PRINT || ENABLE_I2C_SCAN_SERIAL_DEBUG ||
      ENABLE_LINE_TRACK_SERIAL_DEBUG || ENABLE_ULTRASONIC_SERIAL_DEBUG) {
    Serial.begin(DEBUG_SERIAL_BAUD);
    delay(200);
  }

  VisionSerial.begin(OPENMV_UART_BAUD);
  gVisionEnabled = true;
  LoraSerial.begin(LORA_UART_BAUD);

  pinMode(US_LEFT_TRIG_PIN, OUTPUT);
  pinMode(US_LEFT_ECHO_PIN, INPUT);
  pinMode(US_RIGHT_TRIG_PIN, OUTPUT);
  pinMode(US_RIGHT_ECHO_PIN, INPUT);
  pinMode(US_UP_TRIG_PIN, OUTPUT);
  pinMode(US_UP_ECHO_PIN, INPUT);
  pinMode(NODE10_BUTTON_PIN, INPUT_PULLDOWN);
  digitalWrite(US_LEFT_TRIG_PIN, LOW);
  digitalWrite(US_RIGHT_TRIG_PIN, LOW);
  digitalWrite(US_UP_TRIG_PIN, LOW);

  IIC_Motor_Init();
  Wire.setClock(I2C_BUS_CLOCK_HZ);
  Print_I2C_Scan_Result();

  const bool motorFound = Resolve_Motor_I2C_Address();
  if (ENABLE_DEBUG_PRINT || ENABLE_I2C_SCAN_SERIAL_DEBUG) {
    Serial.print("Motor I2C ping 0x");
    if (Motor_model_ADDR < 0x10) {
      Serial.print('0');
    }
    Serial.print(Motor_model_ADDR, HEX);
    Serial.print(": ");
    Serial.println(motorFound ? "OK" : "FAIL");

    Serial.print("IR I2C ping 0x");
    if (IR_I2C_ADDR < 0x10) {
      Serial.print('0');
    }
    Serial.print(IR_I2C_ADDR, HEX);
    Serial.print(": ");
    Serial.println(I2C_Ping(IR_I2C_ADDR) ? "OK" : "FAIL");

    Serial.print("RTC I2C ping 0x");
    Serial.print(DS3231_I2C_ADDR, HEX);
    Serial.print(": ");
    Serial.println(I2C_Ping(DS3231_I2C_ADDR) ? "OK" : "FAIL");
  }

  Set_Motor_Profile(MOTOR_TYPE);

  if (IR_DO_STARTUP_CALIBRATION) {
    IRI2C_WriteByte(IR_I2C_CALIB_REG, 1);
    delay(IR_CALIBRATION_MS);
    IRI2C_WriteByte(IR_I2C_CALIB_REG, 0);
    delay(50);
  }

  gRtcDetected = false;
  gRtcInitializedThisBoot = false;
  if (ENABLE_RTC_I2C) {
    gRtcDetected = I2C_Ping(DS3231_I2C_ADDR);
    RTC_Initialize_On_Boot();
    if (gRtcDetected) {
      Poll_RTC(millis());
    }
  }

  Navigator_Reset();
  hasValidIrData = false;
  lastIrDataMs = 0;
  irI2cReadOkCount = 0;
  irI2cReadFailCount = 0;
  PID_IR_Reset();
  gLostLineActive = false;
  gLastLineErr = 0;
  gLastLineTurnCmd = 0;
  gLastTrackedRaw = 0xFF;
  gLastLostSearchDir = 1;
  strncpy(gLastVisionEvent, "NONE", sizeof(gLastVisionEvent) - 1);
  gLastVisionEvent[sizeof(gLastVisionEvent) - 1] = '\0';
  strncpy(gCurrentClockHHMMSS, "00:00:00", sizeof(gCurrentClockHHMMSS) - 1);
  gCurrentClockHHMMSS[sizeof(gCurrentClockHHMMSS) - 1] = '\0';
  gControlStartMs = millis();

  if (ENABLE_DEBUG_PRINT) {
    Serial.println("TDPS final integration started.");
    Serial.println("Base tracker: version3 line-follow + lost-line only.");
    Serial.print("OpenMV baud: ");
    Serial.println(OPENMV_UART_BAUD);
    Serial.println("LoRa UART RX/TX = PA12/PA11");
    Serial.print("LoRa baud: ");
    Serial.println(LORA_UART_BAUD);
    Serial.print("LoRa fixed header: ");
    Serial.print(LORA_FIXED_TARGET_HIGH, HEX);
    Serial.print(" ");
    Serial.print(LORA_FIXED_TARGET_LOW, HEX);
    Serial.print(" ");
    Serial.println(LORA_FIXED_CHANNEL, HEX);
    Serial.print("RTC enabled/detected: ");
    Serial.print(ENABLE_RTC_I2C ? "ON/" : "OFF/");
    Serial.println(gRtcDetected ? "YES" : "NO");
    Serial.print("RTC init this boot: ");
    Serial.println(gRtcInitializedThisBoot ? "YES" : "NO");
    Serial.print("RTC current time: ");
    Serial.println(gRtcDetected ? gRtcClockHHMMSS : "00:00:00");
    Serial.print("Node10 D7 pin level LEFT/HIGH RIGHT/LOW on PA8: ");
    Serial.println(digitalRead(NODE10_BUTTON_PIN) == HIGH ? "HIGH" : "LOW");
  }
}

void loop() {
  const uint32_t now = millis();

  if ((now - lastIrPollMs) >= IR_I2C_POLL_INTERVAL_MS) {
    lastIrPollMs = now;
    Read_IR_I2C_Data();
  }

  Vision_Poll(now);
  Vision_Poll_Finish_Delay(now);
  Poll_Debug_Command();
  Poll_RTC(now);
  Poll_Arch_LoRa(now);
  Poll_LoRa_Burst(now);
  Debug_Report_Ultrasonic(now);
  Update_Comm_Status_LED(now);

  if (!hasValidIrData) {
    if (OPENMV_NODE_DIRECT_ACTION_MODE) {
      Run_Navigator_Only_No_IR(now);
    } else {
      Motion_Car_Control(0, 0, 0);
      gLastTrackMode = TRACK_MODE_WAIT_IR;
    }
    if (ENABLE_DEBUG_PRINT) {
      static uint32_t lastWaitMs = 0;
      if ((now - lastWaitMs) >= 500) {
        lastWaitMs = now;
        Serial.print("Waiting valid IR I2C data... ok=");
        Serial.print(irI2cReadOkCount);
        Serial.print(" fail=");
        Serial.print(irI2cReadFailCount);
        if (OPENMV_NODE_DIRECT_ACTION_MODE) {
          Serial.print(" navOverride=");
          Serial.print(now < gNavOverrideUntilMs ? "ON" : "OFF");
          Serial.print(" node=");
          Serial.println(gNavLastHandledNode);
        } else {
          Serial.println();
        }
      }
    }
    return;
  }

  if ((now - lastIrDataMs) > IR_DATA_TIMEOUT_MS) {
    hasValidIrData = false;
    if (OPENMV_NODE_DIRECT_ACTION_MODE) {
      Run_Navigator_Only_No_IR(now);
    } else {
      Motion_Car_Control(0, 0, 0);
      gLastTrackMode = TRACK_MODE_WAIT_IR;
    }
    if (ENABLE_DEBUG_PRINT) {
      static uint32_t lastWarnMs = 0;
      if ((now - lastWarnMs) >= 500) {
        lastWarnMs = now;
        if (OPENMV_NODE_DIRECT_ACTION_MODE) {
          Serial.print("IR I2C timeout, navigator-only mode active. node=");
          Serial.println(gNavLastHandledNode);
        } else {
          Serial.println("IR I2C data timeout, motor stopped for protection.");
        }
      }
    }
    return;
  }

  LineWalking();
}
