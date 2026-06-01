#include <Arduino.h>
#include <Wire.h>
#include "bsp_motor_iic.hpp"

// Standalone motor-driver-only test for Nucleo-F411RE + I2C motor board.
// Open this sketch folder alone in Arduino IDE when testing motors.

constexpr unsigned long DEBUG_BAUD = 115200;
constexpr uint32_t I2C_BUS_CLOCK_HZ = 400000;

// Match your current car setup.
constexpr int MOTOR_TYPE = 2;   // 1:520  2:310  3:TT encoder  4:TT DC reduction  5:L-520
constexpr int TEST_SPEED = 220; // increase gradually if the motor does not move
constexpr uint16_t STEP_MS = 1800;
constexpr uint16_t STOP_MS = 1200;

bool I2C_Ping(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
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
    Set_motor_deadzone(1300);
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

void Stop_All() {
  control_speed(0, 0, 0, 0);
}

void Run_Step(const char *label, int16_t m1, int16_t m2, int16_t m3, int16_t m4, uint16_t runMs) {
  Serial.print("STEP: ");
  Serial.print(label);
  Serial.print("  cmd=");
  Serial.print(m1);
  Serial.print(",");
  Serial.print(m2);
  Serial.print(",");
  Serial.print(m3);
  Serial.print(",");
  Serial.println(m4);

  control_speed(m1, m2, m3, m4);
  delay(runMs);
  Stop_All();
  delay(STOP_MS);
}

void setup() {
  Serial.begin(DEBUG_BAUD);
  delay(300);
  Serial.println("Motor driver simple test start.");

  Wire.begin();
  Wire.setClock(I2C_BUS_CLOCK_HZ);
  IIC_Motor_Init();
  delay(100);

  Serial.print("Motor I2C addr: 0x");
  if (Motor_model_ADDR < 0x10) {
    Serial.print('0');
  }
  Serial.println(Motor_model_ADDR, HEX);

  const bool motorAck = I2C_Ping(Motor_model_ADDR);
  Serial.print("Motor board ping: ");
  Serial.println(motorAck ? "OK" : "FAIL");

  Set_Motor_Profile(MOTOR_TYPE);
  Stop_All();
  delay(500);

  Serial.println("Test order: forward -> backward -> left spin -> right spin");
}

void loop() {
  Run_Step("FORWARD", TEST_SPEED, TEST_SPEED, TEST_SPEED, TEST_SPEED, STEP_MS);
  Run_Step("BACKWARD", -TEST_SPEED, -TEST_SPEED, -TEST_SPEED, -TEST_SPEED, STEP_MS);
  Run_Step("LEFT_SPIN", -TEST_SPEED, -TEST_SPEED, TEST_SPEED, TEST_SPEED, STEP_MS);
  Run_Step("RIGHT_SPIN", TEST_SPEED, TEST_SPEED, -TEST_SPEED, -TEST_SPEED, STEP_MS);
}
