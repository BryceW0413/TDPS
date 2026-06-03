#pragma once

int16_t Apply_Min_Wheel_Cmd(int value) {
  if (value == 0 || MIN_ABS_WHEEL_CMD <= 0) {
    return static_cast<int16_t>(value);
  }
  const int absValue = abs(value);
  if (absValue >= MIN_ABS_WHEEL_CMD) {
    return static_cast<int16_t>(value);
  }
  return static_cast<int16_t>(value > 0 ? MIN_ABS_WHEEL_CMD : -MIN_ABS_WHEEL_CMD);
}

bool I2C_Ping(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

void Print_I2C_Scan_Result() {
  if (!(ENABLE_DEBUG_PRINT || ENABLE_I2C_SCAN_SERIAL_DEBUG)) {
    return;
  }

  uint8_t found = 0;
  Serial.println("I2C scan start...");
  for (uint8_t addr = 1; addr < 0x78; addr++) {
    if (I2C_Ping(addr)) {
      found++;
      Serial.print("  found 0x");
      if (addr < 0x10) {
        Serial.print('0');
      }
      Serial.println(addr, HEX);
    }
  }
  Serial.print("I2C devices found: ");
  Serial.println(found);
}

bool Resolve_Motor_I2C_Address() {
  bool motorI2CAck = I2C_Ping(Motor_model_ADDR);
  if (!motorI2CAck) {
    const uint8_t motorAddrCandidates[] = {
        0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27,
        0x28, 0x29, 0x2A, 0x2B, 0x2C, 0x2D, 0x2E, 0x2F};
    for (uint8_t i = 0; i < sizeof(motorAddrCandidates); i++) {
      const uint8_t addr = motorAddrCandidates[i];
      if (addr == IR_I2C_ADDR) {
        continue;
      }
      if (I2C_Ping(addr)) {
        Set_Motor_I2C_Addr(addr);
        motorI2CAck = true;
        break;
      }
    }
  }
  return motorI2CAck;
}

void Set_Motor_Profile(int motorType) {
  if (motorType == 1) {
    Set_motor_type(1);
    delay(100);
    Set_Pluse_Phase(30);
    delay(100);
    Set_Pluse_line(11);
    delay(100);
    Set_Wheel_dis(67.00f);
    delay(100);
    Set_motor_deadzone(1600);
    delay(100);
  } else if (motorType == 2) {
    Set_motor_type(2);
    delay(100);
    Set_Pluse_Phase(20);
    delay(100);
    Set_Pluse_line(13);
    delay(100);
    Set_Wheel_dis(48.00f);
    delay(100);
    Set_motor_deadzone(1900);
    delay(100);
  } else if (motorType == 3) {
    Set_motor_type(3);
    delay(100);
    Set_Pluse_Phase(45);
    delay(100);
    Set_Pluse_line(13);
    delay(100);
    Set_Wheel_dis(68.00f);
    delay(100);
    Set_motor_deadzone(1250);
    delay(100);
  } else if (motorType == 4) {
    Set_motor_type(4);
    delay(100);
    Set_Pluse_Phase(48);
    delay(100);
    Set_motor_deadzone(1000);
    delay(100);
  } else if (motorType == 5) {
    Set_motor_type(1);
    delay(100);
    Set_Pluse_Phase(40);
    delay(100);
    Set_Pluse_line(11);
    delay(100);
    Set_Wheel_dis(67.00f);
    delay(100);
    Set_motor_deadzone(1600);
    delay(100);
  }
}

void car_control_speed(int16_t m1, int16_t m2, int16_t m3, int16_t m4) {
  const uint32_t now = millis();
  const bool sameAsLast = (m1 == gLastMotorCmdM1) && (m2 == gLastMotorCmdM2) &&
                          (m3 == gLastMotorCmdM3) && (m4 == gLastMotorCmdM4);
  const bool isStop = (m1 == 0 && m2 == 0 && m3 == 0 && m4 == 0);
  const bool lastWasStop =
      (gLastMotorCmdM1 == 0 && gLastMotorCmdM2 == 0 &&
       gLastMotorCmdM3 == 0 && gLastMotorCmdM4 == 0);

  if ((now - gLastMotorSendMs) < MOTOR_I2C_SEND_INTERVAL_MS &&
      !(isStop && !lastWasStop)) {
    return;
  }
  if (sameAsLast) {
    return;
  }

  control_speed(m1, m2, m3, m4);
  gLastMotorCmdM1 = m1;
  gLastMotorCmdM2 = m2;
  gLastMotorCmdM3 = m3;
  gLastMotorCmdM4 = m4;
  gLastMotorSendMs = now;
}

void Motion_Car_Control(int16_t V_x, int16_t V_y, int16_t V_z) {
  (void)V_y;
  const float speed_fb = static_cast<float>(V_x);
  const float speed_spin = (static_cast<float>(V_z) / 1000.0f) * CAR_APB;

  if (V_x == 0 && V_y == 0 && V_z == 0) {
    car_control_speed(0, 0, 0, 0);
    return;
  }

  int speed_L1_setup = static_cast<int>(speed_fb + speed_spin);
  int speed_L2_setup = static_cast<int>(speed_fb + speed_spin);
  int speed_R1_setup = static_cast<int>(speed_fb - speed_spin);
  int speed_R2_setup = static_cast<int>(speed_fb - speed_spin);

  speed_L1_setup += LEFT_WHEEL_TRIM;
  speed_L2_setup += LEFT_WHEEL_TRIM;
  speed_R1_setup += RIGHT_WHEEL_TRIM;
  speed_R2_setup += RIGHT_WHEEL_TRIM;

  speed_L1_setup = constrain(speed_L1_setup, -1000, 1000);
  speed_L2_setup = constrain(speed_L2_setup, -1000, 1000);
  speed_R1_setup = constrain(speed_R1_setup, -1000, 1000);
  speed_R2_setup = constrain(speed_R2_setup, -1000, 1000);

  speed_L1_setup = Apply_Min_Wheel_Cmd(speed_L1_setup);
  speed_L2_setup = Apply_Min_Wheel_Cmd(speed_L2_setup);
  speed_R1_setup = Apply_Min_Wheel_Cmd(speed_R1_setup);
  speed_R2_setup = Apply_Min_Wheel_Cmd(speed_R2_setup);

  car_control_speed(speed_L1_setup, speed_L2_setup, speed_R1_setup, speed_R2_setup);
}

