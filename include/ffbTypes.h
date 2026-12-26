#pragma once

#include <cstdint>

// Logitech classic force feedback protocol (Logitech Force Feedback Protocol
// V1.5, images/protocol.pdf). Every output report is 7 bytes:
//   byte 0: F3 F2 F1 F0 | CMD
//   byte 1: FORCE_TYPE or CMD_PARAM
//   byte 2..6: parameters
#define FFB_OUTPUT_REPORT_SIZE 7
#define FFB_NUM_SLOTS 4
#define FFB_SLOT_PARAM_COUNT 5   // bytes 2..6 of the output report

// Commands (Table 3)
enum class EnumFfbCmd : uint8_t {
  DOWNLOAD_FORCE = 0x00,
  DOWNLOAD_AND_PLAY_FORCE = 0x01,
  PLAY_FORCE = 0x02,
  STOP_FORCE = 0x03,
  DEFAULT_SPRING_ON = 0x04,
  DEFAULT_SPRING_OFF = 0x05,
  NORMAL_MODE_OR_EXTENDED = 0x08, // F bits 0000 = normal mode, 1111 = extended command
  SET_LED = 0x09,
  SET_WATCHDOG = 0x0a,
  RAW_MODE = 0x0b,
  REFRESH_FORCE = 0x0c,
  FIXED_TIME_LOOP = 0x0d,
  SET_DEFAULT_SPRING = 0x0e,
  SET_DEAD_BAND = 0x0f,
};

// Extended commands (Table 52), byte 0 == 0xf8
enum class EnumExtendedCommand : uint8_t {
  CHANGE_MODE_TO_DRIVING_FORCE_PRO = 0x01,
  CHANGE_WHEEL_RANGE_TO_200_DEGREES = 0x02,
  CHANGE_WHEEL_RANGE_TO_900_DEGREES = 0x03,
  CHANGE_DEVICE_MODE = 0x09,
  REVERT_IDENTITY = 0x0a,
  SWITCH_TO_G25_IDENTITY_WITH_USB_DETACH = 0x10,
  SWITCH_TO_G25_IDENTITY_WITHOUT_USB_DETACH = 0x11,
  SET_RPM_LEDS = 0x12,
  WHEEL_RANGE_CHANGE = 0x81
};

// Force types (Table 23)
enum class EnumForceType : uint8_t {
  CONSTANT = 0x00,
  SPRING = 0x01,
  DAMPER = 0x02,
  AUTO_CNT_SPRING = 0x03,
  SAWTOOTH_UP = 0x04,
  SAWTOOTH_DN = 0x05,
  TRAPEZOID = 0x06,
  RECTANGLE = 0x07,
  VARIABLE = 0x08,
  RAMP = 0x09,
  SQUARE_WAVE = 0x0A,
  HI_RES_SPRING = 0x0B,
  HI_RES_DAMPER = 0x0C,
  HI_RES_AUTO_CNT_SPRING = 0x0D,
  FRICTION = 0x0E
};

// Parameters of one force slot as downloaded by the host.
// p[0..4] are bytes 2..6 of the output report.
struct FfbSlot {
  uint8_t type;
  uint8_t p[FFB_SLOT_PARAM_COUNT];
};

// Run-time state of one force slot (levels of the time-based effects).
// Reset on Download / Play, kept on Refresh ("continues from its most recent
// level", section 3.1.11).
struct FfbSlotState {
  float level;        // current force level, 0..255 (127.5 = no force)
  uint32_t loops;     // main loops since the last step / state change
  uint32_t count;     // periods played (square wave)
  uint8_t phase;      // effect specific state machine phase
  bool started;       // false until the first evaluation after a reset
};
