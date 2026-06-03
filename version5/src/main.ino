#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "bsp_motor_iic.hpp"

#include "modules/00_config_state.hpp"
#include "modules/10_i2c_motor_motion.hpp"
#include "modules/20_ir_input_pid_debug.hpp"
#include "modules/30_rtc_clock.hpp"
#include "modules/50_ultrasonic.hpp"
#include "modules/60_navigation.hpp"
#include "modules/70_lora_arch.hpp"
#include "modules/80_openmv_vision.hpp"
#include "modules/91_line_walking.hpp"
#include "modules/99_app_lifecycle.hpp"
