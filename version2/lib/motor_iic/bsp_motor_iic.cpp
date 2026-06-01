#include "bsp_motor_iic.hpp"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

uint8_t Motor_model_ADDR = 0x26;
int32_t Encoder_Offset[4] = {0, 0, 0, 0};
int32_t Encoder_Now[4] = {0, 0, 0, 0};
float Motor_Speed_Now[4] = {0.0f, 0.0f, 0.0f, 0.0f};

HardwareSerial MotorSerial(MOTOR_UART_RX_PIN, MOTOR_UART_TX_PIN);

static char rxFrame[96];
static uint8_t rxLen = 0;
static bool rxActive = false;

static void Send_Motor_Frame(const char *frame) {
  if (frame == nullptr) {
    return;
  }
  MotorSerial.write(reinterpret_cast<const uint8_t *>(frame), strlen(frame));
}

static bool Parse_Four_Int32(const char *text, int32_t out[4]) {
  if (text == nullptr || out == nullptr) {
    return false;
  }

  char *endPtr = nullptr;
  for (uint8_t i = 0; i < 4; i++) {
    out[i] = strtol(text, &endPtr, 10);
    if (endPtr == text) {
      return false;
    }
    text = endPtr;
    if (i < 3) {
      if (*text != ',') {
        return false;
      }
      text++;
      while (*text == ' ') {
        text++;
      }
    }
  }
  return *text == '\0';
}

static bool Parse_Four_Float(const char *text, float out[4]) {
  if (text == nullptr || out == nullptr) {
    return false;
  }

  char *endPtr = nullptr;
  for (uint8_t i = 0; i < 4; i++) {
    out[i] = strtof(text, &endPtr);
    if (endPtr == text) {
      return false;
    }
    text = endPtr;
    if (i < 3) {
      if (*text != ',') {
        return false;
      }
      text++;
      while (*text == ' ') {
        text++;
      }
    }
  }
  return *text == '\0';
}

static void Handle_Motor_Frame(const char *frame) {
  if (frame == nullptr) {
    return;
  }

  if (strncmp(frame, "MAll:", 5) == 0) {
    int32_t values[4] = {0, 0, 0, 0};
    if (Parse_Four_Int32(frame + 5, values)) {
      memcpy(Encoder_Now, values, sizeof(Encoder_Now));
    }
  } else if (strncmp(frame, "MTEP:", 5) == 0) {
    int32_t values[4] = {0, 0, 0, 0};
    if (Parse_Four_Int32(frame + 5, values)) {
      memcpy(Encoder_Offset, values, sizeof(Encoder_Offset));
    }
  } else if (strncmp(frame, "MSPD:", 5) == 0) {
    float values[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    if (Parse_Four_Float(frame + 5, values)) {
      memcpy(Motor_Speed_Now, values, sizeof(Motor_Speed_Now));
    }
  }
}

void Motor_UART_Poll(void) {
  while (MotorSerial.available() > 0) {
    const char ch = static_cast<char>(MotorSerial.read());
    if (ch == '$') {
      rxActive = true;
      rxLen = 0;
      memset(rxFrame, 0, sizeof(rxFrame));
    } else if (rxActive && ch == '#') {
      rxFrame[rxLen] = '\0';
      rxActive = false;
      Handle_Motor_Frame(rxFrame);
      rxLen = 0;
    } else if (rxActive) {
      if (rxLen < sizeof(rxFrame) - 1) {
        rxFrame[rxLen++] = ch;
      } else {
        rxActive = false;
        rxLen = 0;
      }
    }
  }
}

void Set_Motor_I2C_Addr(uint8_t addr) { Motor_model_ADDR = addr; }

void IIC_Motor_Init(void) {
  MotorSerial.begin(MOTOR_UART_BAUD);
  delay(20);
  Send_Motor_Frame("$upload:0,0,0#");
}

void Set_motor_type(uint8_t data) {
  char frame[24];
  snprintf(frame, sizeof(frame), "$mtype:%u#", static_cast<unsigned int>(data));
  Send_Motor_Frame(frame);
}

void Set_motor_deadzone(uint16_t data) {
  char frame[28];
  snprintf(frame, sizeof(frame), "$deadzone:%u#", static_cast<unsigned int>(data));
  Send_Motor_Frame(frame);
}

void Set_Pluse_line(uint16_t data) {
  char frame[24];
  snprintf(frame, sizeof(frame), "$mline:%u#", static_cast<unsigned int>(data));
  Send_Motor_Frame(frame);
}

void Set_Pluse_Phase(uint16_t data) {
  char frame[24];
  snprintf(frame, sizeof(frame), "$mphase:%u#", static_cast<unsigned int>(data));
  Send_Motor_Frame(frame);
}

void Set_Wheel_dis(float data) {
  char value[12];
  char frame[28];
  dtostrf(data, 0, 3, value);
  snprintf(frame, sizeof(frame), "$wdiameter:%s#", value);
  Send_Motor_Frame(frame);
}

void control_speed(int16_t m1, int16_t m2, int16_t m3, int16_t m4) {
  char frame[48];
  Motor_UART_Poll();
  snprintf(frame, sizeof(frame), "$spd:%d,%d,%d,%d#", m1, m2, m3, m4);
  Send_Motor_Frame(frame);
}

void control_pwm(int16_t m1, int16_t m2, int16_t m3, int16_t m4) {
  char frame[48];
  Motor_UART_Poll();
  snprintf(frame, sizeof(frame), "$pwm:%d,%d,%d,%d#", m1, m2, m3, m4);
  Send_Motor_Frame(frame);
}

void Read_10_Enconder(void) {
  Send_Motor_Frame("$upload:0,1,0#");
  const uint32_t deadline = millis() + 20;
  while (millis() < deadline) {
    Motor_UART_Poll();
  }
  Send_Motor_Frame("$upload:0,0,0#");
}

void Read_ALL_Enconder(void) {
  Send_Motor_Frame("$upload:1,0,0#");
  const uint32_t deadline = millis() + 20;
  while (millis() < deadline) {
    Motor_UART_Poll();
  }
  Send_Motor_Frame("$upload:0,0,0#");
}
