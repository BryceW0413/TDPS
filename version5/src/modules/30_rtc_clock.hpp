#pragma once

uint8_t BCD_To_Dec(uint8_t value) {
  return static_cast<uint8_t>(((value >> 4) * 10) + (value & 0x0F));
}

uint8_t Dec_To_BCD(uint8_t value) {
  return static_cast<uint8_t>(((value / 10) << 4) | (value % 10));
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
      Dec_To_BCD(1),  // day-of-week placeholder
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
    gRtcDetected = true;
    strncpy(gRtcClockHHMMSS, rtcClock, sizeof(gRtcClockHHMMSS) - 1);
    gRtcClockHHMMSS[sizeof(gRtcClockHHMMSS) - 1] = '\0';
  }
}

