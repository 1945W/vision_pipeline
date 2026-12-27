#pragma once

#include <cstdint>

constexpr uint8_t HAT_CENTER = 0;
constexpr uint8_t BUTTON_A = 0;
constexpr uint8_t BUTTON_B = 1;
constexpr uint8_t BUTTON_X = 3;
constexpr uint8_t BUTTON_Y = 4;
constexpr uint8_t BUTTON_TL = 6;
constexpr uint8_t BUTTON_TR = 7;

class USBHIDGamepad {
 public:
  void begin() {}
  bool send(int8_t, int8_t, int8_t rightX, int8_t rightY,
            int8_t leftTrigger, int8_t rightTrigger, uint8_t, uint32_t buttons) {
    x = rightX;
    y = rightY;
    lt = leftTrigger;
    rt = rightTrigger;
    buttonMask = buttons;
    ++sendCount;
    return true;
  }

  int8_t x = 0;
  int8_t y = 0;
  int8_t lt = 0;
  int8_t rt = 0;
  uint32_t buttonMask = 0;
  uint32_t sendCount = 0;
};
