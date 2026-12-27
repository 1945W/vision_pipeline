#ifdef NDEBUG
#undef NDEBUG
#endif

#include <cassert>
#include <cstdint>
#include <vector>

#include "../esp32_s3_bridge.ino"

FakeSerialClass Serial;
FakeUsbDevice USB;

namespace {
uint32_t fakeTimeUs = 0;

std::vector<uint8_t> makeControl(int16_t dx, int16_t dy, uint8_t flags, uint8_t seq) {
  std::vector<uint8_t> frame(16, 0);
  frame[0] = 0xAA;
  frame[1] = 0x55;
  const uint16_t x = static_cast<uint16_t>(dx);
  const uint16_t y = static_cast<uint16_t>(dy);
  frame[2] = static_cast<uint8_t>(x);
  frame[3] = static_cast<uint8_t>(x >> 8);
  frame[4] = static_cast<uint8_t>(y);
  frame[5] = static_cast<uint8_t>(y >> 8);
  frame[6] = flags;
  frame[7] = 4;
  frame[8] = 100;
  frame[9] = 0;
  frame[10] = 0;
  frame[11] = 0;
  frame[12] = 127;
  frame[13] = 40;
  frame[14] = seq;
  for (size_t i = 0; i < 15; ++i) frame[15] ^= frame[i];
  return frame;
}

void advance(uint32_t deltaUs) {
  fakeTimeUs += deltaUs;
}

void enqueue(const std::vector<uint8_t> &frame) {
  Serial.feed(frame.data(), frame.size());
}

void assertValidTelemetry(size_t offset, uint8_t ackSeq) {
  assert(Serial.output.size() >= offset + 12);
  const uint8_t *frame = Serial.output.data() + offset;
  assert(frame[0] == 0xAA && frame[1] == 0x56);
  assert(frame[10] == ackSeq);
  uint8_t crc = 0;
  for (size_t i = 0; i < 11; ++i) crc ^= frame[i];
  assert(frame[11] == crc);
}
}  // namespace

uint32_t millis() {
  return fakeTimeUs / 1000;
}

uint32_t micros() {
  return fakeTimeUs;
}

int main() {
  setup();

  // One telemetry response and one relative movement for a single command.
  enqueue(makeControl(30, -12, 0x0A, 7));  // telemetry + HID mouse
  loop();
  assert(mouse.lastX == 30 && mouse.lastY == -12);
  assert(mouse.totalX == 30 && mouse.totalY == -12);
  assertValidTelemetry(0, 7);
  advance(1000);
  loop();
  assert(mouse.lastX == 0 && mouse.lastY == 0);
  assert(mouse.totalX == 30 && mouse.totalY == -12);
  assert(Serial.output.size() == 12);  // no repeated ACK without another request
  size_t expectedOutputBytes = 12;

#ifdef ENABLE_USB_HOST_VICTRIX
  victrixController.Xbox360Connected = true;
  victrixController.rightX = 16383;
  victrixController.rightY = -16384;
  victrixController.buttons = (1U << L2) | (1U << L1) | (1U << Y);
  pollVictrix();
  assert(physRx == 63 && physRy == -63);
  assert(buttonsMask == ((1U << 0) | (1U << 2) | (1U << 7)));
  enqueue(makeControl(0, 0, 0x02, 0x22));
  advance(1000);
  loop();
  assertValidTelemetry(12, 0x22);
  assert((Serial.output[14] & 0x02) != 0);
  expectedOutputBytes += 12;
  victrixController.Xbox360Connected = false;
#endif

  // A bad XOR frame neither moves the mouse nor generates an ACK.
  auto badFrame = makeControl(90, 50, 0x0A, 8);
  badFrame[15] ^= 0x80;
  enqueue(badFrame);
  advance(1000);
  loop();
  assert(mouse.totalX == 30 && mouse.totalY == -12);
  assert(Serial.output.size() == expectedOutputBytes);

  // A queued request gets its one response even when the link is fail-safe.
  advance(151000);
  loop();
  Serial.output.clear();
  queueTelemetry(0x31);
  advance(1000);
  loop();
  assertValidTelemetry(0, 0x31);
  assert((Serial.output[2] & 0x04) != 0);

  // A zero-flags release clears pending correction, EMA state, and HID buttons.
  control.flags = 0x09;
  pendingDx = 25;
  pendingDy = -9;
  smoothedX = 48.0f;
  smoothedY = -30.0f;
  outRx = 48;
  outRy = -30;
  publishHid(false, true);
  assert(mouse.buttonMask == MOUSE_LEFT);
  enqueue(makeControl(0, 0, 0, 9));
  loop();
  assert(mouse.buttonMask == 0);
  assert(pendingDx == 0 && pendingDy == 0);
  assert(smoothedX == 0.0f && smoothedY == 0.0f);
  assert(outRx == 0 && outRy == 0);
}
