#pragma once

#include <cstdint>

constexpr uint8_t MOUSE_LEFT = 1;

class USBHIDMouse {
 public:
  void begin() {}
  void move(int8_t dx, int8_t dy, int8_t = 0, int8_t = 0) {
    totalX += dx;
    totalY += dy;
    lastX = dx;
    lastY = dy;
    ++moveCount;
  }
  void buttons(uint8_t value) { buttonMask = value; }

  int32_t totalX = 0;
  int32_t totalY = 0;
  int8_t lastX = 0;
  int8_t lastY = 0;
  uint8_t buttonMask = 0;
  uint32_t moveCount = 0;
};
