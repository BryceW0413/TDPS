#include <Arduino.h>
#include <Wire.h>
#include <stdio.h>
#include <string.h>

// Standalone test sketch:
// - upward ultrasonic trigger
// - LoRa fixed-mode send
// - optional DS3231 time read
//
// Board: Nucleo-F411RE
// LoRa : D36(PA12 RX) <- LoRa TX, D37(PA11 TX) -> LoRa RX
// US up: D5(PB4 TRIG), D6(PB10 ECHO)
// I2C  : D14(PB9 SDA), D15(PB8 SCL)

constexpr unsigned long DEBUG_SERIAL_BAUD = 115200;
constexpr unsigned long LORA_UART_BAUD = 115200;
constexpr uint32_t I2C_BUS_CLOCK_HZ = 100000;
constexpr bool ENABLE_RTC_I2C = true;
constexpr bool RTC_AUTO_INIT_FROM_BUILD_TIME = true;
constexpr bool RTC_FORCE_SET_ON_BOOT = false;  // Set to false after the first successful init.
constexpr bool ENABLE_UPWARD_ULTRASONIC_PRINT = true;

constexpr uint8_t LORA_FIXED_TARGET_HIGH = 0x00;
constexpr uint8_t LORA_FIXED_TARGET_LOW = 0x01;
constexpr uint8_t LORA_FIXED_CHANNEL = 10;
constexpr bool APPEND_PAYLOAD_LF = true;

constexpr char TEAM_NUMBER[] = "017";
constexpr char TEAM_NAME[] = "Play On 5";

constexpr uint32_t US_UP_TRIG_PIN = PB4;   // D5
constexpr uint32_t US_UP_ECHO_PIN = PB10;  // D6
constexpr unsigned long US_PULSE_TIMEOUT_US = 8000UL;
constexpr uint8_t US_AVG_SAMPLES = 2;
constexpr uint16_t US_SAMPLE_GAP_MS = 8;
constexpr uint16_t US_VALID_MIN_CM = 2;
constexpr uint16_t US_VALID_MAX_CM = 300;

constexpr uint16_t ARCH_TRIGGER_MIN_CM = 10;
constexpr uint16_t ARCH_TRIGGER_MAX_CM = 30;
constexpr uint16_t ARCH_RELEASE_CM = 40;
constexpr uint8_t ARCH_STABLE_HITS = 3;
constexpr uint16_t ARCH_SAMPLE_PERIOD_MS = 80;
constexpr uint16_t REPORT_REARM_MS = 900;
constexpr uint32_t REPORT_INTERVAL_MS = 1000UL;

constexpr uint8_t DS3231_I2C_ADDR = 0x68;

HardwareSerial LoraSerial(PA12, PA11);  // RX, TX

bool gRtcDetected = false;
bool gRtcInitializedThisBoot = false;
uint32_t gLastRtcPollMs = 0;
uint32_t gBootMs = 0;
uint32_t gLastReportMs = 0;
char gRtcClockHHMMSS[9] = "00:00:00";

bool I2C_Ping(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

uint8_t BCD_To_Dec(uint8_t value) {
  return static_cast<uint8_t>(((value >> 4) * 10) + (value & 0x0F));
}

uint8_t Dec_To_BCD(uint8_t value) {
  return static_cast<uint8_t>(((value / 10) << 4) | (value % 10));
}

bool I2C_Read_Registers(uint8_t addr, uint8_t regAddr, uint8_t *outData, size_t len) {
  if (outData == nullptr || len == 0) {
    return false;
  }

  Wire.beginTransmission(addr);
  Wire.write(regAddr);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  const size_t received = static_cast<size_t>(
      Wire.requestFrom(static_cast<int>(addr), static_cast<int>(len)));
  if (received != len) {
    return false;
  }

  for (size_t i = 0; i < len && Wire.available(); i++) {
    outData[i] = static_cast<uint8_t>(Wire.read());
  }
  return true;
}

bool I2C_Write_Registers(uint8_t addr, uint8_t regAddr, const uint8_t *data, size_t len) {
  if (data == nullptr || len == 0) {
    return false;
  }

  Wire.beginTransmission(addr);
  Wire.write(regAddr);
  for (size_t i = 0; i < len; i++) {
    Wire.write(data[i]);
  }
  return (Wire.endTransmission() == 0);
}

uint8_t Build_Month_To_Number(const char *monthText) {
  if (monthText == nullptr) {
    return 0;
  }

  if (strncmp(monthText, "Jan", 3) == 0) return 1;
  if (strncmp(monthText, "Feb", 3) == 0) return 2;
  if (strncmp(monthText, "Mar", 3) == 0) return 3;
  if (strncmp(monthText, "Apr", 3) == 0) return 4;
  if (strncmp(monthText, "May", 3) == 0) return 5;
  if (strncmp(monthText, "Jun", 3) == 0) return 6;
  if (strncmp(monthText, "Jul", 3) == 0) return 7;
  if (strncmp(monthText, "Aug", 3) == 0) return 8;
  if (strncmp(monthText, "Sep", 3) == 0) return 9;
  if (strncmp(monthText, "Oct", 3) == 0) return 10;
  if (strncmp(monthText, "Nov", 3) == 0) return 11;
  if (strncmp(monthText, "Dec", 3) == 0) return 12;
  return 0;
}

bool RTC_Parse_Build_Date_Time(uint8_t *outYear, uint8_t *outMonth, uint8_t *outDay,
                               uint8_t *outHour, uint8_t *outMinute, uint8_t *outSecond) {
  if (outYear == nullptr || outMonth == nullptr || outDay == nullptr ||
      outHour == nullptr || outMinute == nullptr || outSecond == nullptr) {
    return false;
  }

  char monthText[4] = {0};
  int day = 0;
  int year = 0;
  int hour = 0;
  int minute = 0;
  int second = 0;

  if (sscanf(__DATE__, "%3s %d %d", monthText, &day, &year) != 3) {
    return false;
  }
  if (sscanf(__TIME__, "%d:%d:%d", &hour, &minute, &second) != 3) {
    return false;
  }

  const uint8_t month = Build_Month_To_Number(monthText);
  if (month == 0 || day < 1 || day > 31 || year < 2000 || year > 2099 ||
      hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 59) {
    return false;
  }

  *outYear = static_cast<uint8_t>(year - 2000);
  *outMonth = month;
  *outDay = static_cast<uint8_t>(day);
  *outHour = static_cast<uint8_t>(hour);
  *outMinute = static_cast<uint8_t>(minute);
  *outSecond = static_cast<uint8_t>(second);
  return true;
}

bool RTC_Read_Status_Register(uint8_t *outStatus) {
  if (outStatus == nullptr) {
    return false;
  }
  return I2C_Read_Registers(DS3231_I2C_ADDR, 0x0F, outStatus, 1);
}

bool RTC_Write_Status_Register(uint8_t statusValue) {
  return I2C_Write_Registers(DS3231_I2C_ADDR, 0x0F, &statusValue, 1);
}

bool RTC_Clear_Oscillator_Stop_Flag() {
  uint8_t statusReg = 0;
  if (!RTC_Read_Status_Register(&statusReg)) {
    return false;
  }
  statusReg &= static_cast<uint8_t>(~0x80);
  return RTC_Write_Status_Register(statusReg);
}

bool RTC_Has_Lost_Time() {
  uint8_t statusReg = 0;
  if (!RTC_Read_Status_Register(&statusReg)) {
    return true;
  }
  return (statusReg & 0x80) != 0;
}

bool RTC_Set_From_Build_Time() {
  uint8_t year = 0;
  uint8_t month = 0;
  uint8_t day = 0;
  uint8_t hour = 0;
  uint8_t minute = 0;
  uint8_t second = 0;
  if (!RTC_Parse_Build_Date_Time(&year, &month, &day, &hour, &minute, &second)) {
    return false;
  }

  const uint8_t dateTimeRegs[7] = {
      Dec_To_BCD(second),
      Dec_To_BCD(minute),
      Dec_To_BCD(hour),
      Dec_To_BCD(1),  // day of week placeholder
      Dec_To_BCD(day),
      Dec_To_BCD(month),
      Dec_To_BCD(year)};

  if (!I2C_Write_Registers(DS3231_I2C_ADDR, 0x00, dateTimeRegs, sizeof(dateTimeRegs))) {
    return false;
  }
  return RTC_Clear_Oscillator_Stop_Flag();
}

bool RTC_Read_Time_String(char *outClock, size_t outSize) {
  if (outClock == nullptr || outSize < 9) {
    return false;
  }

  uint8_t raw[3] = {0};
  if (!I2C_Read_Registers(DS3231_I2C_ADDR, 0x00, raw, sizeof(raw))) {
    return false;
  }

  const uint8_t ss = BCD_To_Dec(raw[0] & 0x7F);
  const uint8_t mm = BCD_To_Dec(raw[1] & 0x7F);
  const uint8_t hh = BCD_To_Dec(raw[2] & 0x3F);
  if (ss > 59 || mm > 59 || hh > 23) {
    return false;
  }

  snprintf(outClock, outSize, "%02u:%02u:%02u", hh, mm, ss);
  return true;
}

void RTC_Initialize_On_Boot() {
  if (!ENABLE_RTC_I2C || !gRtcDetected || !RTC_AUTO_INIT_FROM_BUILD_TIME) {
    return;
  }

  const bool needInit = RTC_FORCE_SET_ON_BOOT || RTC_Has_Lost_Time();
  if (!needInit) {
    return;
  }

  gRtcInitializedThisBoot = RTC_Set_From_Build_Time();
}

void Poll_RTC(uint32_t nowMs) {
  if (!ENABLE_RTC_I2C || !gRtcDetected) {
    return;
  }
  if (gLastRtcPollMs != 0 && (nowMs - gLastRtcPollMs) < 500) {
    return;
  }
  gLastRtcPollMs = nowMs;

  char rtcClock[9] = {0};
  if (RTC_Read_Time_String(rtcClock, sizeof(rtcClock))) {
    strncpy(gRtcClockHHMMSS, rtcClock, sizeof(gRtcClockHHMMSS) - 1);
    gRtcClockHHMMSS[sizeof(gRtcClockHHMMSS) - 1] = '\0';
  }
}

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
  Format_MMSS(nowMs - gBootMs, elapsedMMSS, sizeof(elapsedMMSS));

  const char *clockSource = gRtcDetected ? gRtcClockHHMMSS : "00:00:00";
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

void Send_Interval_Report(uint32_t nowMs) {
  char payload[48] = {0};
  Build_LoRa_Payload(nowMs, payload, sizeof(payload));
  LoRa_Send_Fixed_Frame(payload);

  if (ENABLE_UPWARD_ULTRASONIC_PRINT) {
    const float upCm = Read_Ultrasonic_Average_Cm(US_UP_TRIG_PIN, US_UP_ECHO_PIN);
    Serial.print("UP cm = ");
    if (Is_Valid_Cm(upCm)) {
      Serial.println(upCm, 2);
    } else {
      Serial.println("-1.00");
    }
  }

  Serial.print("LoRa TX: ");
  Serial.println(payload);
  Serial.print("Fixed header HEX: ");
  Serial.print(LORA_FIXED_TARGET_HIGH, HEX);
  Serial.print(" ");
  Serial.print(LORA_FIXED_TARGET_LOW, HEX);
  Serial.print(" ");
  Serial.println(LORA_FIXED_CHANNEL, HEX);
  Serial.print("LF appended: ");
  Serial.println(APPEND_PAYLOAD_LF ? "YES" : "NO");
}

void setup() {
  Serial.begin(DEBUG_SERIAL_BAUD);
  delay(200);

  if (ENABLE_RTC_I2C) {
    Wire.begin();
    Wire.setClock(I2C_BUS_CLOCK_HZ);
  }

  LoraSerial.begin(LORA_UART_BAUD);

  pinMode(US_UP_TRIG_PIN, OUTPUT);
  pinMode(US_UP_ECHO_PIN, INPUT);
  digitalWrite(US_UP_TRIG_PIN, LOW);

  gRtcDetected = false;
  if (ENABLE_RTC_I2C) {
    gRtcDetected = I2C_Ping(DS3231_I2C_ADDR);
    RTC_Initialize_On_Boot();
  }
  if (ENABLE_RTC_I2C && gRtcDetected) {
    Poll_RTC(millis());
  }

  gBootMs = millis();

  Serial.println("Upward ultrasonic + LoRa fixed-mode test started.");
  Serial.print("LoRa UART RX/TX = PA12/PA11, baud = ");
  Serial.println(LORA_UART_BAUD);
  Serial.print("US up TRIG/ECHO = PB4/PB10");
  Serial.println();
  Serial.print("RTC enabled/detected: ");
  Serial.print(ENABLE_RTC_I2C ? "ON/" : "OFF/");
  Serial.println(gRtcDetected ? "YES" : "NO");
  Serial.print("RTC init this boot: ");
  Serial.println(gRtcInitializedThisBoot ? "YES" : "NO");
  Serial.print("RTC force set on boot: ");
  Serial.println(RTC_FORCE_SET_ON_BOOT ? "YES" : "NO");
  Serial.print("RTC current time: ");
  Serial.println(gRtcDetected ? gRtcClockHHMMSS : "00:00:00");
  Serial.print("US print enabled: ");
  Serial.println(ENABLE_UPWARD_ULTRASONIC_PRINT ? "YES" : "NO");
  Serial.print("Fixed header = ");
  Serial.print("0x");
  Serial.print(LORA_FIXED_TARGET_HIGH, HEX);
  Serial.print(" 0x");
  Serial.print(LORA_FIXED_TARGET_LOW, HEX);
  Serial.print(" 0x");
  Serial.println(LORA_FIXED_CHANNEL, HEX);
  Serial.println("Mode: send fixed packet every 1 second.");
}

void loop() {
  const uint32_t now = millis();
  Poll_RTC(now);

  if (gLastReportMs == 0 || (now - gLastReportMs) >= REPORT_INTERVAL_MS) {
    gLastReportMs = now;
    Send_Interval_Report(now);
  }
}
