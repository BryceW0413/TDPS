#pragma once

// Arduino setup and loop.

void setup() {
#ifdef LED_BUILTIN
  if (ENABLE_COMM_STATUS_LED) {
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, LOW);
  }
#endif

  if (ENABLE_DEBUG_PRINT || ENABLE_OPENMV_SERIAL_ECHO || ENABLE_LINE_TRACK_SERIAL_DEBUG ||
      ENABLE_IR_STATUS_SERIAL_DEBUG || ENABLE_I2C_SCAN_SERIAL_DEBUG ||
      ENABLE_ULTRASONIC_SERIAL_DEBUG) {
    Serial.begin(DEBUG_SERIAL_BAUD);
    delay(200);
  }

  if (IR_INPUT_MODE == 1) {
    IRSerial.begin(IR_UART_BAUD);
  }
  if (ENABLE_OPENMV_VISION && IR_INPUT_MODE == 0) {
    VisionSerial.begin(OPENMV_UART_BAUD);
    gVisionEnabled = true;
  } else {
    gVisionEnabled = false;
  }
  LoraSerial.begin(LORA_UART_BAUD);

  pinMode(US_LEFT_TRIG_PIN, OUTPUT);
  pinMode(US_LEFT_ECHO_PIN, INPUT);
  pinMode(US_RIGHT_TRIG_PIN, OUTPUT);
  pinMode(US_RIGHT_ECHO_PIN, INPUT);
  pinMode(US_UP_TRIG_PIN, OUTPUT);
  pinMode(US_UP_ECHO_PIN, INPUT);
  digitalWrite(US_LEFT_TRIG_PIN, LOW);
  digitalWrite(US_RIGHT_TRIG_PIN, LOW);
  digitalWrite(US_UP_TRIG_PIN, LOW);

  IIC_Motor_Init();
#if defined(PB8) && defined(PB9)
  Wire.setSCL(PB8);  // D15
  Wire.setSDA(PB9);  // D14
#endif
  Wire.begin();
  Wire.setClock(I2C_BUS_CLOCK_HZ);
  Print_I2C_Scan_Result();
  Print_I2C_Ping_Status();

  bool motorI2CAck = false;
  if (!MOTOR_CHASSIS_USE_UART) {
    motorI2CAck = I2C_Ping(Motor_model_ADDR);
  }
  if (!MOTOR_CHASSIS_USE_UART && !motorI2CAck) {
    const uint8_t motorAddrCandidates[] = {0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27,
                                           0x28, 0x29, 0x2A, 0x2B, 0x2C, 0x2D, 0x2E, 0x2F};
    for (uint8_t i = 0; i < sizeof(motorAddrCandidates); i++) {
      const uint8_t addr = motorAddrCandidates[i];
      if (addr == IR_I2C_ADDR) {
        if (ENABLE_DEBUG_PRINT) {
          Serial.println("IR sensor detected.");
        }
        continue;
      }
      if (I2C_Ping(addr)) {
        Set_Motor_I2C_Addr(addr);
        motorI2CAck = true;
        break;
      }
    }
  }

  if (ENABLE_DEBUG_PRINT || ENABLE_I2C_SCAN_SERIAL_DEBUG) {
    if (MOTOR_CHASSIS_USE_UART) {
      Serial.print("Motor UART RX/TX: PA12/PA11, baud=");
      Serial.println(MOTOR_UART_BAUD);
      Serial.println("Motor I2C ping skipped (chassis is using UART).");
    } else {
      Serial.print("Motor I2C ping 0x");
      if (Motor_model_ADDR < 0x10) {
        Serial.print('0');
      }
      Serial.print(Motor_model_ADDR, HEX);
      Serial.print(": ");
      Serial.println(motorI2CAck ? "OK" : "FAIL");
      if (!motorI2CAck) {
        Serial.println("Motor board not found on I2C bus. Check motor board power and SDA/SCL wiring.");
      }
    }
  }
  if (IR_INPUT_MODE == 0 && ENABLE_DEBUG_PRINT) {
    const bool irI2CAck = I2C_Ping(IR_I2C_ADDR);
    Serial.print("IR I2C ping 0x");
    if (IR_I2C_ADDR < 0x10) {
      Serial.print('0');
    }
    Serial.print(IR_I2C_ADDR, HEX);
    Serial.print(": ");
    Serial.println(irI2CAck ? "OK" : "FAIL");
  }
  if (IR_INPUT_MODE == 0 && ENABLE_I2C_SCAN_SERIAL_DEBUG && !ENABLE_DEBUG_PRINT) {
    const bool irI2CAck = I2C_Ping(IR_I2C_ADDR);
    Serial.print("IR I2C ping 0x");
    if (IR_I2C_ADDR < 0x10) {
      Serial.print('0');
    }
    Serial.print(IR_I2C_ADDR, HEX);
    Serial.print(": ");
    Serial.println(irI2CAck ? "OK" : "FAIL");
  }
  Set_Motor_Profile(MOTOR_TYPE);
  gRtcDetected = false;
  if (ENABLE_RTC_I2C) {
    gRtcDetected = I2C_Ping(DS3231_I2C_ADDR);
    if (gRtcDetected) {
      Poll_RTC(millis());
    }
  }
  gOledDetected = false;
  if (ENABLE_OLED_DISPLAY) {
    gOledDetected = OLED_Init();
    if (gOledDetected) {
      OLED_ClearBuffer();
      OLED_Update();
    }
  }

  if (IR_INPUT_MODE == 0 && IR_DO_STARTUP_CALIBRATION) {
    if (ENABLE_DEBUG_PRINT) {
      Serial.println("IR I2C calibration start: move sensors across black/white...");
    }
    const bool startOk = IRI2C_WriteByte(IR_I2C_CALIB_REG, 1);
    delay(IR_CALIBRATION_MS);
    const bool stopOk = IRI2C_WriteByte(IR_I2C_CALIB_REG, 0);
    delay(50);
    if (ENABLE_DEBUG_PRINT) {
      Serial.print("IR calibration cmd: start=");
      Serial.print(startOk ? "OK" : "FAIL");
      Serial.print(" stop=");
      Serial.println(stopOk ? "OK" : "FAIL");
    }
  }

  if (ENABLE_MOTOR_BRINGUP_TEST && ENABLE_MOTOR_OUTPUT) {
    if (ENABLE_DEBUG_PRINT) {
      Serial.print("Motor bring-up test cmd=");
      Serial.print(MOTOR_BRINGUP_TEST_CMD);
      Serial.print(" for ");
      Serial.print(MOTOR_BRINGUP_TEST_MS);
      Serial.println("ms");
    }
    car_control_speed(MOTOR_BRINGUP_TEST_CMD, MOTOR_BRINGUP_TEST_CMD,
                      MOTOR_BRINGUP_TEST_CMD, MOTOR_BRINGUP_TEST_CMD);
    delay(MOTOR_BRINGUP_TEST_MS);
    car_control_speed(0, 0, 0, 0);
    delay(150);
  }

  hasValidIrData = false;
  lastIrDataMs = 0;
  irI2cReadOkCount = 0;
  irI2cReadFailCount = 0;
  irUartReadOkCount = 0;
  irUartReadFailCount = 0;
  irUartByteCount = 0;
  irFrameParseFailCount = 0;
  Navigator_Reset();
  LineFollow_SetMode(START_MODE);
  strncpy(gLastVisionEvent, "NONE", sizeof(gLastVisionEvent) - 1);
  gLastVisionEvent[sizeof(gLastVisionEvent) - 1] = '\0';
  gLastVisionConf = 0;
  gLastVisionNodeIdx = 0;
  strncpy(gCurrentClockHHMMSS, "00:00:00", sizeof(gCurrentClockHHMMSS) - 1);
  gCurrentClockHHMMSS[sizeof(gCurrentClockHHMMSS) - 1] = '\0';

  if (ENABLE_DEBUG_PRINT) {
    if (IR_INPUT_MODE == 0) {
      Serial.println("Nucleo-F411RE line tracking started (IR over I2C).");
      Serial.print("IR I2C addr: 0x");
      if (IR_I2C_ADDR < 0x10) {
        Serial.print('0');
      }
      Serial.println(IR_I2C_ADDR, HEX);
    } else {
      Serial.println("Nucleo-F411RE line tracking started (IR over UART).");
      Serial.print("IR UART pins RX/TX: D2(PA10)/D8(PA9), baud=");
      Serial.println(IR_UART_BAUD);
      Serial.print("IR UART decode mode: ");
      if (IR_UART_DECODE_MODE == 0) {
        Serial.println("RAW_BYTE");
      } else if (IR_UART_DECODE_MODE == 1) {
        Serial.println("ASCII_8BIT");
      } else {
        Serial.println("AUTO");
      }
    }
    Serial.print("IR bit invert: ");
    Serial.println(IR_BIT_INVERT ? "ON" : "OFF");
    Serial.print("Debug print every(ms): ");
    Serial.println(LINE_DEBUG_PRINT_MS);
    Serial.print("IR status debug: ");
    Serial.print(ENABLE_IR_STATUS_SERIAL_DEBUG ? "ON every " : "OFF");
    if (ENABLE_IR_STATUS_SERIAL_DEBUG) {
      Serial.print(IR_STATUS_PRINT_MS);
      Serial.println("ms");
    } else {
      Serial.println();
    }
    Serial.print("Line polarity (0=black): ");
    Serial.println(IR_LINE_IS_ZERO ? "YES" : "NO");
    Serial.print("Line mode start: ");
    Serial.println(START_MODE == MODE_RIGHT ? "RIGHT" : "LEFT");
    Serial.print("Ref params speed/per/search/hold: ");
    Serial.print(IRR_SPEED);
    Serial.print("/");
    Serial.print(VZ_PER_ERR);
    Serial.print("/");
    Serial.print(VZ_SEARCH_LEFT);
    Serial.print("..");
    Serial.print(VZ_SEARCH_RIGHT);
    Serial.print("/");
    Serial.println(TURN_HOLD);
    Serial.print("Ref turn left/right: ");
    Serial.print(VZ_TURN_LEFT);
    Serial.print("/");
    Serial.println(VZ_TURN_RIGHT);
    Serial.print("PID Kp/Ki/Kd: ");
    Serial.print(IRTrack_Trun_KP, 1);
    Serial.print("/");
    Serial.print(IRTrack_Trun_KI, 1);
    Serial.print("/");
    Serial.println(IRTrack_Trun_KD, 1);
    Serial.print("Startup soft speed: ");
    if (ENABLE_STARTUP_SOFT_SPEED) {
      Serial.print(STARTUP_SOFT_MS);
      Serial.print("ms/");
      Serial.println(STARTUP_SOFT_SPEED);
    } else {
      Serial.println("OFF");
    }
    Serial.println("Lost recover: use last search direction from Line_following-master logic");
    Serial.print("OpenMV vision: ");
    if (gVisionEnabled) {
      Serial.print("ON baud=");
      Serial.println(OPENMV_UART_BAUD);
    } else if (ENABLE_OPENMV_VISION && IR_INPUT_MODE == 1) {
      Serial.println("DISABLED (pin conflict with IR UART mode)");
    } else {
      Serial.println("OFF");
    }
    Serial.print("Route profile: ");
    Serial.println(ROUTE_MIRROR ? "B (mirror)" : "A");
    Serial.print("Match mode: ");
    Serial.println(MATCH_MODE ? "ON" : "OFF");
    Serial.print("Node straight/turn/arc speed: ");
    Serial.print(NAV_STRAIGHT_SPEED);
    Serial.print("/");
    Serial.print(NAV_TURN_SPEED);
    Serial.print("/");
    Serial.println(NAV_ARC_SPEED);
    Serial.print("LoRa baud/maxSend: ");
    Serial.print(LORA_UART_BAUD);
    Serial.print("/");
    Serial.println(LORA_MAX_SEND_COUNT);
    Serial.print("Arch trigger/release(cm): ");
    Serial.print(ARCH_TRIGGER_MIN_CM);
    Serial.print("-");
    Serial.print(ARCH_TRIGGER_MAX_CM);
    Serial.print("/");
    Serial.println(ARCH_RELEASE_CM);
    Serial.print("Obstacle detect window(cm): ");
    Serial.print(OBSTACLE_DETECT_MIN_CM);
    Serial.print("-");
    Serial.println(OBSTACLE_DETECT_MAX_CM);
    Serial.print("RTC/OLED: ");
    Serial.print(gRtcDetected ? "RTC_OK" : "RTC_FAIL");
    Serial.print(" / ");
    Serial.println(gOledDetected ? "OLED_OK" : "OLED_FAIL");
  }

  gControlStartMs = millis();
}

void loop() {
  const uint32_t now = millis();

  if (IR_INPUT_MODE == 0) {
    if ((now - gLastIrPollMs) >= IR_I2C_POLL_INTERVAL_MS) {
      gLastIrPollMs = now;
      Read_IR_I2C_Data();
    }
  } else {
    Read_IR_UART_Data();
  }
  Vision_Poll(now);
  Poll_Debug_Command();
  Poll_RTC(now);
  Poll_Arch_LoRa(now);
  Poll_LoRa_Burst(now);
  Motor_UART_Poll();
  Print_IR_Status_Debug(now);
  Debug_Report_Ultrasonic(now);
  Update_Comm_Status_LED(now);

  if (!hasValidIrData) {
    Motion_Car_Control(gLastAppliedSpeedCmd, 0, TURN_SIGN * gLastAppliedTurnCmd);
    gLastTrackMode = TRACK_MODE_WAIT_IR;
    Display_Set_Line_Hud_State("WAIT");
    Display_Render(now);
    if (ENABLE_IR_STATUS_SERIAL_DEBUG || ENABLE_LINE_TRACK_SERIAL_DEBUG) {
      static uint32_t lastWaitMs = 0;
      if (now - lastWaitMs > 500) {
        lastWaitMs = now;
        if (IR_INPUT_MODE == 0) {
          Serial.print("Waiting valid IR I2C data... ok=");
          Serial.print(irI2cReadOkCount);
          Serial.print(" fail=");
          Serial.println(irI2cReadFailCount);
        } else {
          Serial.print("Waiting valid IR UART data... ok=");
          Serial.print(irUartReadOkCount);
          Serial.print(" fail=");
          Serial.print(irUartReadFailCount);
          Serial.print(" bytes=");
          Serial.print(irUartByteCount);
          Serial.print(" frameFail=");
          Serial.println(irFrameParseFailCount);
        }
      }
    }
    return;
  }

  if (now - lastIrDataMs > IR_DATA_TIMEOUT_MS) {
    if (ENABLE_IR_STATUS_SERIAL_DEBUG || ENABLE_LINE_TRACK_SERIAL_DEBUG) {
      static uint32_t lastWarnMs = 0;
      if (now - lastWarnMs > 500) {
        lastWarnMs = now;
        if (IR_INPUT_MODE == 0) {
          Serial.println("IR I2C data timeout, keep running with last valid line.");
        } else {
          Serial.println("IR UART data timeout, keep running with last valid line.");
        }
      }
    }
  }

  LineWalking();
  Display_Render(now);
  Print_Encoder_Debug();
}
