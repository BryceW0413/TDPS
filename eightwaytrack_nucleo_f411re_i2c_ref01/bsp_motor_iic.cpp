#include "bsp_motor_iic.hpp"

uint8_t Motor_model_ADDR = 0x26;
int32_t Encoder_Offset[4] = {0, 0, 0, 0};
int32_t Encoder_Now[4] = {0, 0, 0, 0};

static void i2cWrite(uint8_t devAddr, uint8_t regAddr, uint8_t length, const uint8_t *data) {
  Wire.beginTransmission(devAddr);
  Wire.write(regAddr);
  for (uint8_t i = 0; i < length; i++) {
    Wire.write(data[i]);
  }
  Wire.endTransmission();
}

static void i2cRead(uint8_t devAddr, uint8_t regAddr, uint8_t length, uint8_t *data) {
  Wire.beginTransmission(devAddr);
  Wire.write(regAddr);
  Wire.endTransmission(false);

  const uint8_t received = static_cast<uint8_t>(Wire.requestFrom(devAddr, length));
  uint8_t i = 0;
  for (; i < received && Wire.available(); i++) {
    data[i] = static_cast<uint8_t>(Wire.read());
  }
  for (; i < length; i++) {
    data[i] = 0;
  }
}

static void float_to_bytes(float f, uint8_t *bytes) { memcpy(bytes, &f, sizeof(float)); }

void Set_Motor_I2C_Addr(uint8_t addr) { Motor_model_ADDR = addr; }

void IIC_Motor_Init(void) {
#if defined(PB8) && defined(PB9)
  Wire.setSCL(PB8);  // D15
  Wire.setSDA(PB9);  // D14
#endif
  Wire.begin();
  Wire.setClock(100000);
}

void Set_motor_type(uint8_t data) {
  // Use 1 byte to avoid stack over-read.
  i2cWrite(Motor_model_ADDR, MOTOR_TYPE_REG, 1, &data);
}

void Set_motor_deadzone(uint16_t data) {
  uint8_t buf_tempzone[2] = {
      static_cast<uint8_t>((data >> 8) & 0xFF),
      static_cast<uint8_t>(data & 0xFF)};
  i2cWrite(Motor_model_ADDR, MOTOR_DeadZONE_REG, 2, buf_tempzone);
}

void Set_Pluse_line(uint16_t data) {
  uint8_t buf_templine[2] = {
      static_cast<uint8_t>((data >> 8) & 0xFF),
      static_cast<uint8_t>(data & 0xFF)};
  i2cWrite(Motor_model_ADDR, MOTOR_PluseLine_REG, 2, buf_templine);
}

void Set_Pluse_Phase(uint16_t data) {
  uint8_t buf_tempPhase[2] = {
      static_cast<uint8_t>((data >> 8) & 0xFF),
      static_cast<uint8_t>(data & 0xFF)};
  i2cWrite(Motor_model_ADDR, MOTOR_PlusePhase_REG, 2, buf_tempPhase);
}

void Set_Wheel_dis(float data) {
  uint8_t bytes[4];
  float_to_bytes(data, bytes);
  i2cWrite(Motor_model_ADDR, WHEEL_DIA_REG, 4, bytes);
}

void control_speed(int16_t m1, int16_t m2, int16_t m3, int16_t m4) {
  uint8_t speed[8] = {
      static_cast<uint8_t>((m1 >> 8) & 0xFF), static_cast<uint8_t>(m1 & 0xFF),
      static_cast<uint8_t>((m2 >> 8) & 0xFF), static_cast<uint8_t>(m2 & 0xFF),
      static_cast<uint8_t>((m3 >> 8) & 0xFF), static_cast<uint8_t>(m3 & 0xFF),
      static_cast<uint8_t>((m4 >> 8) & 0xFF), static_cast<uint8_t>(m4 & 0xFF)};
  i2cWrite(Motor_model_ADDR, SPEED_Control_REG, 8, speed);
}

void control_pwm(int16_t m1, int16_t m2, int16_t m3, int16_t m4) {
  uint8_t pwm[8] = {
      static_cast<uint8_t>((m1 >> 8) & 0xFF), static_cast<uint8_t>(m1 & 0xFF),
      static_cast<uint8_t>((m2 >> 8) & 0xFF), static_cast<uint8_t>(m2 & 0xFF),
      static_cast<uint8_t>((m3 >> 8) & 0xFF), static_cast<uint8_t>(m3 & 0xFF),
      static_cast<uint8_t>((m4 >> 8) & 0xFF), static_cast<uint8_t>(m4 & 0xFF)};
  i2cWrite(Motor_model_ADDR, PWM_Control_REG, 8, pwm);
}

void Read_10_Enconder(void) {
  uint8_t buf[2];

  i2cRead(Motor_model_ADDR, READ_TEN_M1Enconer_REG, 2, buf);
  Encoder_Offset[0] = static_cast<int16_t>((buf[0] << 8) | buf[1]);

  i2cRead(Motor_model_ADDR, READ_TEN_M2Enconer_REG, 2, buf);
  Encoder_Offset[1] = static_cast<int16_t>((buf[0] << 8) | buf[1]);

  i2cRead(Motor_model_ADDR, READ_TEN_M3Enconer_REG, 2, buf);
  Encoder_Offset[2] = static_cast<int16_t>((buf[0] << 8) | buf[1]);

  i2cRead(Motor_model_ADDR, READ_TEN_M4Enconer_REG, 2, buf);
  Encoder_Offset[3] = static_cast<int16_t>((buf[0] << 8) | buf[1]);
}

void Read_ALL_Enconder(void) {
  uint8_t high[2];
  uint8_t low[2];

  i2cRead(Motor_model_ADDR, READ_ALLHigh_M1_REG, 2, high);
  i2cRead(Motor_model_ADDR, READ_ALLLOW_M1_REG, 2, low);
  Encoder_Now[0] = (static_cast<int32_t>(high[0]) << 24) |
                   (static_cast<int32_t>(high[1]) << 16) |
                   (static_cast<int32_t>(low[0]) << 8) |
                   static_cast<int32_t>(low[1]);

  i2cRead(Motor_model_ADDR, READ_ALLHigh_M2_REG, 2, high);
  i2cRead(Motor_model_ADDR, READ_ALLLOW_M2_REG, 2, low);
  Encoder_Now[1] = (static_cast<int32_t>(high[0]) << 24) |
                   (static_cast<int32_t>(high[1]) << 16) |
                   (static_cast<int32_t>(low[0]) << 8) |
                   static_cast<int32_t>(low[1]);

  i2cRead(Motor_model_ADDR, READ_ALLHigh_M3_REG, 2, high);
  i2cRead(Motor_model_ADDR, READ_ALLLOW_M3_REG, 2, low);
  Encoder_Now[2] = (static_cast<int32_t>(high[0]) << 24) |
                   (static_cast<int32_t>(high[1]) << 16) |
                   (static_cast<int32_t>(low[0]) << 8) |
                   static_cast<int32_t>(low[1]);

  i2cRead(Motor_model_ADDR, READ_ALLHigh_M4_REG, 2, high);
  i2cRead(Motor_model_ADDR, READ_ALLLOW_M4_REG, 2, low);
  Encoder_Now[3] = (static_cast<int32_t>(high[0]) << 24) |
                   (static_cast<int32_t>(high[1]) << 16) |
                   (static_cast<int32_t>(low[0]) << 8) |
                   static_cast<int32_t>(low[1]);
}
