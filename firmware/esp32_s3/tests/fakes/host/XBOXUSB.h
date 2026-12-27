#pragma once

#include <cstdint>
#include "Usb.h"

enum ButtonEnum {
  L2,
  R2,
  L1,
  R1,
  A,
  B,
  X,
  Y
};

enum AnalogHatEnum {
  RightHatX,
  RightHatY
};

class XBOXUSB {
 public:
  explicit XBOXUSB(class USB *) {}
  int16_t getAnalogHat(AnalogHatEnum axis) const {
    return axis == RightHatX ? rightX : rightY;
  }
  uint8_t getButtonPress(ButtonEnum button) const {
    return (buttons & (1U << button)) != 0;
  }

  bool Xbox360Connected = false;
  int16_t rightX = 0;
  int16_t rightY = 0;
  uint8_t buttons = 0;
};
