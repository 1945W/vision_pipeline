#include <Arduino.h>

#ifdef ENABLE_USB_HOST_VICTRIX
#include <XBOXUSB.h>
class USB victrixHost;
XBOXUSB victrixController(&victrixHost);
#endif

#include <USB.h>
#include <USBHIDGamepad.h>
#include <USBHIDMouse.h>
#include <algorithm>
#include <string.h>

namespace {

constexpr uint32_t kBaudRate = 921600;
constexpr uint32_t kTickUs = 1000;
constexpr uint32_t kFailsafeMs = 150;
constexpr uint8_t kControlHeader0 = 0xAA;
constexpr uint8_t kControlHeader1 = 0x55;
constexpr uint8_t kTelemetryHeader1 = 0x56;
constexpr uint8_t kControlLength = 16;
constexpr uint8_t kTelemetryLength = 12;
constexpr uint8_t kTelemetryQueueLength = 32;

constexpr uint8_t kFlagTrigger = 0x01;
constexpr uint8_t kFlagTelemetry = 0x02;
constexpr uint8_t kFlagRapidFire = 0x04;
constexpr uint8_t kFlagMouseMode = 0x08;

USBHIDGamepad gamepad;
USBHIDMouse mouse;

struct Control {
  int16_t dx = 0;
  int16_t dy = 0;
  uint8_t flags = 0;
  uint8_t deadzone = 4;
  uint8_t gain = 100;
  uint8_t smoothing = 25;
  uint8_t curve = 0;
  uint8_t minBoost = 0;
  uint8_t maxStep = 127;
  uint8_t burstMs = 40;
  uint8_t seq = 0;
};

Control control;
uint8_t rxFrame[kControlLength];
uint8_t telemetrySeqQueue[kTelemetryQueueLength];
uint8_t telemetryQueueHead = 0;
uint8_t telemetryQueueTail = 0;
uint8_t telemetryQueueCount = 0;
uint8_t rxUsed = 0;
uint32_t lastValidFrameMs = 0;
uint32_t nextTickUs = 0;
uint32_t burstStartedMs = 0;
float smoothedX = 0.0f;
float smoothedY = 0.0f;
int8_t physRx = 0;
int8_t physRy = 0;
int8_t outRx = 0;
int8_t outRy = 0;
uint8_t buttonsMask = 0;
bool haveValidFrame = false;
bool immediateRelease = false;
int32_t pendingDx = 0;
int32_t pendingDy = 0;
#ifdef ENABLE_USB_HOST_VICTRIX
bool usbHostReady = false;
#endif

void publishHid(bool failsafe, bool trigger);

uint8_t xorBytes(const uint8_t *bytes, uint8_t length) {
  uint8_t value = 0;
  for (uint8_t i = 0; i < length; ++i) {
    value ^= bytes[i];
  }
  return value;
}

int16_t readInt16LE(const uint8_t *bytes) {
  const uint16_t value = static_cast<uint16_t>(bytes[0]) |
                         (static_cast<uint16_t>(bytes[1]) << 8);
  return static_cast<int16_t>(value);
}

void writeInt16LE(uint8_t *bytes, uint16_t value) {
  bytes[0] = static_cast<uint8_t>(value & 0xFF);
  bytes[1] = static_cast<uint8_t>(value >> 8);
}

void queueTelemetry(uint8_t seq) {
  if (telemetryQueueCount == kTelemetryQueueLength) {
    return;
  }
  telemetrySeqQueue[telemetryQueueTail] = seq;
  telemetryQueueTail = (telemetryQueueTail + 1) % kTelemetryQueueLength;
  ++telemetryQueueCount;
}

bool popTelemetrySeq(uint8_t &seq) {
  if (telemetryQueueCount == 0) {
    return false;
  }
  seq = telemetrySeqQueue[telemetryQueueHead];
  telemetryQueueHead = (telemetryQueueHead + 1) % kTelemetryQueueLength;
  --telemetryQueueCount;
  return true;
}

int16_t clampInt16Delta(int16_t value) {
  return constrain(value, -32767, 32767);
}

int8_t clampStick(float value) {
  return static_cast<int8_t>(constrain(lroundf(value), -127L, 127L));
}

void discardBadFrameAndResync() {
  uint8_t nextHeader = 1;
  while (nextHeader < kControlLength && rxFrame[nextHeader] != kControlHeader0) {
    ++nextHeader;
  }
  if (nextHeader == kControlLength) {
    rxUsed = 0;
    return;
  }
  const uint8_t remaining = kControlLength - nextHeader;
  memmove(rxFrame, rxFrame + nextHeader, remaining);
  rxUsed = remaining;
}

void acceptControlFrame() {
  if (rxFrame[1] != kControlHeader1 || xorBytes(rxFrame, 15) != rxFrame[15]) {
    discardBadFrameAndResync();
    return;
  }

  control.dx = clampInt16Delta(readInt16LE(rxFrame + 2));
  control.dy = clampInt16Delta(readInt16LE(rxFrame + 4));
  control.flags = rxFrame[6];
  control.deadzone = constrain(rxFrame[7], 0, 30);
  control.gain = constrain(rxFrame[8], 10, 250);
  control.smoothing = constrain(rxFrame[9], 0, 90);
  control.curve = rxFrame[10] <= 2 ? rxFrame[10] : 0;
  control.minBoost = constrain(rxFrame[11], 0, 32);
  control.maxStep = constrain(rxFrame[12], 10, 127);
  control.burstMs = constrain(rxFrame[13], 10, 250);
  control.seq = rxFrame[14];
  pendingDx = constrain(pendingDx + control.dx, -32767L, 32767L);
  pendingDy = constrain(pendingDy + control.dy, -32767L, 32767L);
  if (control.flags & kFlagTelemetry) {
    queueTelemetry(control.seq);
  }
  if (control.flags == 0 && control.dx == 0 && control.dy == 0) {
    pendingDx = 0;
    pendingDy = 0;
    smoothedX = 0.0f;
    smoothedY = 0.0f;
    outRx = 0;
    outRy = 0;
    burstStartedMs = 0;
    immediateRelease = true;
    publishHid(true, false);
  }
  lastValidFrameMs = millis();
  haveValidFrame = true;
  rxUsed = 0;
}

void readControlSerial() {
  while (Serial.available() > 0) {
    const uint8_t value = static_cast<uint8_t>(Serial.read());
    if (rxUsed == 0) {
      if (value == kControlHeader0) {
        rxFrame[rxUsed++] = value;
      }
      continue;
    }

    if (rxUsed == 1 && value != kControlHeader1) {
      rxUsed = value == kControlHeader0 ? 1 : 0;
      if (rxUsed == 1) {
        rxFrame[0] = value;
      }
      continue;
    }

    rxFrame[rxUsed++] = value;
    if (rxUsed == kControlLength) {
      acceptControlFrame();
    }
  }
}

void pollVictrix() {
  physRx = 0;
  physRy = 0;
  buttonsMask = 0;
#ifdef ENABLE_USB_HOST_VICTRIX
  if (!usbHostReady) {
    return;
  }
  if (!victrixController.Xbox360Connected) {
    return;
  }

  const int16_t rawX = victrixController.getAnalogHat(RightHatX);
  const int16_t rawY = victrixController.getAnalogHat(RightHatY);
  physRx = static_cast<int8_t>(constrain((static_cast<long>(rawX) * 127L) / 32767L,
                                         -127L, 127L));
  physRy = static_cast<int8_t>(constrain((static_cast<long>(rawY) * 127L) / 32767L,
                                         -127L, 127L));
  if (victrixController.getButtonPress(L2)) buttonsMask |= 1U << 0;
  if (victrixController.getButtonPress(R2)) buttonsMask |= 1U << 1;
  if (victrixController.getButtonPress(L1)) buttonsMask |= 1U << 2;
  if (victrixController.getButtonPress(R1)) buttonsMask |= 1U << 3;
  if (victrixController.getButtonPress(A))  buttonsMask |= 1U << 4;
  if (victrixController.getButtonPress(B))  buttonsMask |= 1U << 5;
  if (victrixController.getButtonPress(X))  buttonsMask |= 1U << 6;
  if (victrixController.getButtonPress(Y))  buttonsMask |= 1U << 7;
#endif
}

float applyDeadzone(int8_t value) {
  return abs(static_cast<int>(value)) <= control.deadzone ? 0.0f : value;
}

float shapeCorrection(int16_t delta) {
  float value = static_cast<float>(delta) * (static_cast<float>(control.gain) / 100.0f);
  value = constrain(value, -127.0f, 127.0f);
  const float magnitude = fabsf(value) / 127.0f;
  if (control.curve == 1) {
    value = copysignf(sqrtf(magnitude) * 127.0f, value);
  } else if (control.curve == 2) {
    const float shaped = magnitude * magnitude * (3.0f - 2.0f * magnitude);
    value = copysignf(shaped * 127.0f, value);
  }

  if (control.minBoost > 0 && value != 0.0f && fabsf(value) < control.minBoost) {
    value = copysignf(static_cast<float>(control.minBoost), value);
  }
  return value;
}

bool triggerIsOn(uint32_t nowMs) {
  if ((control.flags & kFlagTrigger) == 0) {
    burstStartedMs = nowMs;
    return false;
  }
  if ((control.flags & kFlagRapidFire) == 0) {
    burstStartedMs = nowMs;
    return true;
  }

  if (burstStartedMs == 0) {
    burstStartedMs = nowMs;
  }
  const uint32_t halfPeriodMs = constrain(control.burstMs, 10, 250);
  return ((nowMs - burstStartedMs) / halfPeriodMs) % 2 == 0;
}

void publishHid(bool failsafe, bool trigger) {
  const int8_t x = failsafe ? 0 : outRx;
  const int8_t y = failsafe ? 0 : outRy;
  const uint8_t mask = failsafe ? 0 : buttonsMask;
  const bool mouseMode = !failsafe && (control.flags & kFlagMouseMode) != 0;
  if (mouseMode) {
    mouse.move(x, y);
    mouse.buttons(trigger ? MOUSE_LEFT : 0);
    gamepad.send(0, 0, 0, 0, 0, 0, HAT_CENTER, 0);
  } else {
    mouse.buttons(0);
    uint32_t gamepadButtons = 0;
    if (mask & (1U << 4)) gamepadButtons |= 1UL << BUTTON_A;
    if (mask & (1U << 5)) gamepadButtons |= 1UL << BUTTON_B;
    if (mask & (1U << 6)) gamepadButtons |= 1UL << BUTTON_X;
    if (mask & (1U << 7)) gamepadButtons |= 1UL << BUTTON_Y;
    if (mask & (1U << 2)) gamepadButtons |= 1UL << BUTTON_TL;
    if (mask & (1U << 3)) gamepadButtons |= 1UL << BUTTON_TR;
    gamepad.send(0, 0, x, y,
                 (mask & (1U << 0)) ? 127 : 0,
                 (trigger || (mask & (1U << 1))) ? 127 : 0,
                 HAT_CENTER, gamepadButtons);
  }
}

void sendTelemetry(bool failsafe, uint16_t loopUs) {
  if (Serial.availableForWrite() < kTelemetryLength) {
    return;
  }
  uint8_t ackSeq = 0;
  if (!popTelemetrySeq(ackSeq)) {
    return;
  }

  uint8_t frame[kTelemetryLength] = {
      kControlHeader0, kTelemetryHeader1, 0, buttonsMask,
      static_cast<uint8_t>(physRx), static_cast<uint8_t>(physRy),
      static_cast<uint8_t>(outRx), static_cast<uint8_t>(outRy),
      0, 0, ackSeq, 0};
  frame[2] = 0x01;
#ifdef ENABLE_USB_HOST_VICTRIX
  if (usbHostReady && victrixController.Xbox360Connected) {
    frame[2] |= 0x02;
  }
#endif
  if (failsafe) {
    frame[2] |= 0x04;
  }
  writeInt16LE(frame + 8, loopUs);
  frame[11] = xorBytes(frame, 11);
  Serial.write(frame, sizeof(frame));
}

void runDspTick() {
  const uint32_t startedUs = micros();
  const uint32_t nowMs = millis();
  const bool failsafe = !haveValidFrame || nowMs - lastValidFrameMs > kFailsafeMs;
  pollVictrix();

  if (immediateRelease || failsafe) {
    smoothedX = 0.0f;
    smoothedY = 0.0f;
    outRx = 0;
    outRy = 0;
    immediateRelease = false;
  } else {
    const int16_t tickDx = static_cast<int16_t>(pendingDx);
    const int16_t tickDy = static_cast<int16_t>(pendingDy);
    pendingDx = 0;
    pendingDy = 0;
    const float correctionX = shapeCorrection(tickDx);
    const float correctionY = shapeCorrection(tickDy);
    float targetX = applyDeadzone(physRx) + correctionX;
    float targetY = applyDeadzone(physRy) + correctionY;
    targetX = constrain(targetX, -static_cast<float>(control.maxStep),
                        static_cast<float>(control.maxStep));
    targetY = constrain(targetY, -static_cast<float>(control.maxStep),
                        static_cast<float>(control.maxStep));

    const float alpha = 1.0f - static_cast<float>(control.smoothing) / 100.0f;
    smoothedX += alpha * (targetX - smoothedX);
    smoothedY += alpha * (targetY - smoothedY);
    outRx = clampStick(smoothedX);
    outRy = clampStick(smoothedY);
  }

  const bool trigger = !failsafe && triggerIsOn(nowMs);
  publishHid(failsafe, trigger);
  const uint16_t loopUs = static_cast<uint16_t>(
      std::min(static_cast<uint32_t>(micros() - startedUs), uint32_t{65535}));
  sendTelemetry(failsafe, loopUs);
}

}  // namespace

void setup() {
  Serial.begin(kBaudRate);
  gamepad.begin();
  mouse.begin();
  USB.begin();

#ifdef ENABLE_USB_HOST_VICTRIX
  usbHostReady = victrixHost.Init() == 0;
#endif

  lastValidFrameMs = millis();
  nextTickUs = micros();
}

void loop() {
  readControlSerial();
#ifdef ENABLE_USB_HOST_VICTRIX
  if (usbHostReady) {
    victrixHost.Task();
  }
#endif

  const uint32_t nowUs = micros();
  if (static_cast<int32_t>(nowUs - nextTickUs) >= 0) {
    nextTickUs += kTickUs;
    runDspTick();
    if (static_cast<int32_t>(micros() - nextTickUs) >= 0) {
      nextTickUs = micros() + kTickUs;
    }
  }
}
