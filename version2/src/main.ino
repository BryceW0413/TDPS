#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "bsp_motor_iic.hpp"

// Version 2 main firmware is split by function area. Modules are included in
// the original dependency order so global names and direct calls stay unchanged.
#include "modules/00_config_state.hpp"
#include "modules/10_i2c_rtc.hpp"
#include "modules/20_oled_display.hpp"
#include "modules/30_status_led.hpp"
#include "modules/40_motor_motion.hpp"
#include "modules/50_line_math.hpp"
#include "modules/60_ir_input.hpp"
#include "modules/70_navigation_ultrasonic.hpp"
#include "modules/80_lora_vision.hpp"
#include "modules/90_debug_commands.hpp"
#include "modules/91_line_walking.hpp"
#include "modules/92_encoder_debug.hpp"
#include "modules/99_app_lifecycle.hpp"
